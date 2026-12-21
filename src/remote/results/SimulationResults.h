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

// An assembly study result's participant role row.
struct SimStudyParticipant {
  uint64_t occurrence;
  std::string name;
  std::string role;
};
LOBOLE_RESULT(SimStudyParticipant, occurrence, name, role)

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
  // The fill meshed as tets (fill: true), its volume.
  std::optional<double> fill_volume_mm3;
  std::vector<SimShellLeftOut> left_out;
  std::string note;
};
LOBOLE_RESULT(SimShellPlan, body, faces, modelled_volume_mm3, body_volume_mm3,
              filled_volume_mm3, fill_volume_mm3, left_out, note)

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
  std::optional<bool> fill;
  std::optional<SimShellPlan> resolved;
  std::optional<std::string> error;
};
LOBOLE_RESULT(SimShellRow, body, faces, thickness_mm, thickness_mm_expr,
              measured, smooth, layup, tie, fill, resolved, error)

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
  // A remote load's moment beside its force; a spread load's wrench.
  std::optional<std::array<double, 3>> moment_n_mm;
  std::optional<std::array<double, 3>> force_xyz_n;
  // A mate_reaction load's source: the assembly tab, its reaction case and
  // mate (ids), and the side named, if one is.
  std::optional<uint64_t> assembly;
  std::optional<uint64_t> reaction_case;
  std::optional<uint64_t> mate;
  std::optional<std::string> side;
  std::optional<std::string> case_;
  std::optional<std::variant<StudyRegionBand, StudyRegionSphere>> region;
  // A preload: its screw, and the preload stated (left out: its own
  // tightening's, `preload_from`).
  std::optional<uint64_t> fastener;
  std::optional<std::string> fastener_name;
  std::optional<double> preload_n;
  std::optional<std::string> preload_n_expr;
  std::optional<std::string> preload_from;
};
LOBOLE_RESULT(StudyLoadRow, id, type, contact_with, contact_with_name, face,
              occurrence, occurrence_name, temperature_c, power_w, flux_w_m2,
              film_w_m2k, ambient_c, body, magnitude, fix_rotation, friction,
              hold, dx_mm, dx_mm_expr, dy_mm, dy_mm_expr, dz_mm, dz_mm_expr,
              frame, direction, torque_nmm, axis_origin_mm, axis_dir,
              axis_from_face, force_n, point_mm, moment_n_mm, force_xyz_n,
              assembly, reaction_case, mate, side, case_, region, fastener,
              fastener_name, preload_n, preload_n_expr, preload_from)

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
  // A beam study's, where the case states its own.
  std::optional<double> allowable_mpa;
  std::optional<double> buckling_safety_factor;
};
LOBOLE_RESULT(StudyLoadCaseRow, name, weight, allowable_mpa,
              buckling_safety_factor)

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

// A thermal load on a structural study: a thermal study's field, a uniform
// temperature, or an expression of the coordinates.
struct StudyThermalLoadRow {
  std::optional<uint64_t> from_study;
  std::optional<double> uniform_c;
  std::optional<std::string> field_c;
  std::optional<double> stress_free_c;
};
LOBOLE_RESULT(StudyThermalLoadRow, from_study, uniform_c, field_c,
              stress_free_c)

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
  // A beam study's: what its cases allow unless they state their own.
  std::optional<double> allowable_mpa;
  std::optional<double> buckling_safety_factor;
};
LOBOLE_RESULT(StudyRow, converge, filter_radius, has_results, id, keep_faces,
              keep_outs, load_cases, loads, max_iterations, mesh_size, name,
              num_modes, refinements, stale, type, volume_fraction, shape_from,
              solver, nonlinear, participants, material, free, keep,
              thermal_load, allowable_mpa, buckling_safety_factor)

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

// The parameters of a fix's RPC (`method`), null where the caller chooses.
struct StudyFixParams {
  std::optional<uint64_t> id;
  std::optional<uint64_t> study;
  std::optional<std::string> type;
  std::optional<remote::Nullable<std::string>> face;
  std::optional<std::string> body_name;
  std::optional<remote::Nullable<std::string>> material;
  std::optional<bool> free;
  std::optional<remote::Nullable<std::vector<StudyLoadCaseRow>>> load_cases;
  std::optional<remote::Nullable<double>> temperature_c;
  std::optional<remote::Nullable<uint64_t>> occurrence;
};
LOBOLE_RESULT(StudyFixParams, id, study, type, face, body_name, material, free,
              load_cases, temperature_c, occurrence)

// The call that fixes a problem: `params` are that method's, null where the
// caller still has to choose (`note` says what).
struct StudyFixRow {
  std::optional<std::string> method;
  std::optional<StudyFixParams> params;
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

// load_cases_from_reactions: the load cases it added, the loads in them
// and the placement whose mates they are.
struct LoadCasesFromReactions : SimEdit {
  std::vector<std::string> cases;
  std::vector<uint64_t> loads;
  std::string occurrence;
  // Its mates left out: each between two fixed occurrences, carrying what
  // the statics cannot know.
  std::vector<std::string> skipped;
  // With `join`: the cases of `cases` the study had already, which took
  // these loads beside their own.
  std::vector<std::string> joined;
};
LOBOLE_RESULT_EXTENDS(LoadCasesFromReactions, SimEdit, cases, loads, occurrence,
                      skipped, joined)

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

// A run the memory guard refused (docs/simulation/README.md#a-memory-refusal):
// the guard's own record, as a refusal's diagnostic carries it.
struct StudyMemoryRefusal {
  std::string stage;
  uint64_t need_bytes;
  uint64_t available_bytes;
  std::optional<uint64_t> dofs;
  std::optional<uint64_t> elements;
};
LOBOLE_RESULT(StudyMemoryRefusal, stage, need_bytes, available_bytes, dofs,
              elements)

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
  // A failed job's refusal on memory, when that is why it failed.
  std::optional<StudyMemoryRefusal> refused_on_memory;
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
              seconds, error, refused_on_memory, cancel_reason, meshing,
              estimate, solver, memory_estimate_bytes, load_fraction,
              iterations, gpu_declined, iteration, max_iterations, compliance,
              max_change, volume_fraction, has_results, converged, cancelled,
              solve_seconds, stale, input_hash, mesh)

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

// --- shell bodies (run_study, study_results) ---------------------------------

struct SimShellBodyFace {
  int face;
  double thickness_mm;
  std::optional<std::string> element;
};
LOBOLE_RESULT(SimShellBodyFace, face, thickness_mm, element)

struct SimShellSurfacePeak {
  double max_von_mises_mpa;
  std::array<double, 3> at_mm;
};
LOBOLE_RESULT(SimShellSurfacePeak, max_von_mises_mpa, at_mm)

struct SimShellSurfaces {
  SimShellSurfacePeak top;
  SimShellSurfacePeak mid;
  SimShellSurfacePeak bottom;
};
LOBOLE_RESULT(SimShellSurfaces, top, mid, bottom)

struct SimShellStressRange {
  double max;
  double min;
};
LOBOLE_RESULT(SimShellStressRange, max, min)

struct SimShellPlyFailure {
  double max_stress;
  std::string mode;
  std::array<double, 3> max_stress_at_mm;
  double tsai_wu;
  std::array<double, 3> tsai_wu_at_mm;
};
LOBOLE_RESULT(SimShellPlyFailure, max_stress, mode, max_stress_at_mm, tsai_wu,
              tsai_wu_at_mm)

struct SimShellPlyResult {
  size_t ply;
  std::string material;
  double thickness_mm;
  double angle_deg;
  std::optional<SimShellStressRange> sigma1_mpa;
  std::optional<SimShellStressRange> sigma2_mpa;
  std::optional<double> tau12_max_mpa;
  std::optional<remote::Nullable<SimShellPlyFailure>> failure;
};
LOBOLE_RESULT(SimShellPlyResult, ply, material, thickness_mm, angle_deg,
              sigma1_mpa, sigma2_mpa, tau12_max_mpa, failure)

struct SimShellWrinkling {
  double index;
  std::optional<int> ply;
  std::optional<std::array<double, 3>> at_mm;
  std::optional<std::string> note;
};
LOBOLE_RESULT(SimShellWrinkling, index, ply, at_mm, note)

struct SimShellCoreResult {
  int ply;
  double lever_mm;
  double tau_l_max_mpa;
  double tau_w_max_mpa;
  remote::Nullable<double> shear_index;
  std::optional<std::array<double, 3>> shear_index_at_mm;
  std::optional<std::string> shear_note;
  remote::Nullable<SimShellWrinkling> wrinkling;
  std::optional<std::string> wrinkling_note;
};
LOBOLE_RESULT(SimShellCoreResult, ply, lever_mm, tau_l_max_mpa, tau_w_max_mpa,
              shear_index, shear_index_at_mm, shear_note, wrinkling,
              wrinkling_note)

struct SimShellGoverning {
  std::string kind;
  size_t ply;
  std::optional<double> tsai_wu;
  std::optional<double> max_stress;
  std::optional<std::string> mode;
  std::string criterion;
  std::array<double, 3> at_mm;
  double index;
  remote::Nullable<double> factor_of_safety;
};
LOBOLE_RESULT(SimShellGoverning, kind, ply, tsai_wu, max_stress, mode,
              criterion, at_mm, index, factor_of_safety)

struct SimLaminateGoverning : SimShellGoverning {
  std::string body;
  std::vector<int> faces;
};
LOBOLE_RESULT_EXTENDS(SimLaminateGoverning, SimShellGoverning, body, faces)

struct SimShellLaminateResult {
  std::vector<int> faces;
  std::array<double, 3> reference_direction;
  double thickness_mm;
  double mass_per_area_kg_m2;
  std::vector<SimShellPlyResult> plies;
  std::optional<SimShellCoreResult> core;
  std::optional<remote::Nullable<SimShellGoverning>> governing;
  std::optional<std::string> note;
};
LOBOLE_RESULT(SimShellLaminateResult, faces, reference_direction, thickness_mm,
              mass_per_area_kg_m2, plies, core, governing, note)

// A shell body's fill meshed as tet10 and tied to its walls.
struct SimShellFill {
  double volume_mm3;
  int tets;
  int tied_nodes;
};
LOBOLE_RESULT(SimShellFill, volume_mm3, tets, tied_nodes)

struct SimShellBodyResult {
  int elements;
  int nodes;
  std::vector<SimShellBodyFace> faces;
  double modelled_volume_mm3;
  double body_volume_mm3;
  std::vector<SimShellLeftOut> left_out;
  std::string note;
  std::optional<SimShellSurfaces> surfaces;
  std::optional<int> junction_nodes;
  std::optional<int> foot_nodes;
  std::optional<SimShellFill> fill;
  std::optional<std::vector<SimShellLaminateResult>> laminates;
};
LOBOLE_RESULT(SimShellBodyResult, elements, nodes, faces, modelled_volume_mm3,
              body_volume_mm3, left_out, note, surfaces, junction_nodes,
              foot_nodes, fill, laminates)

// --- beam studies (RemoteBeam.cpp, run_study, study_results) -----------------

struct BeamInHouseAgreement {
  double max_displacement_rel;
  double max_von_mises_rel;
};
LOBOLE_RESULT(BeamInHouseAgreement, max_displacement_rel, max_von_mises_rel)

struct BeamFrameMember {
  std::string name;
  std::string member;
  double od_mm;
  double wall_mm;
  std::string material;
  double path_length_mm;
  std::array<double, 2> modelled_mm;
  size_t elements;
};
LOBOLE_RESULT(BeamFrameMember, name, member, od_mm, wall_mm, material,
              path_length_mm, modelled_mm, elements)

struct BeamFrameJoint {
  std::array<std::string, 2> members;
  std::string kind;
  std::array<double, 3> at_mm;
  double eccentricity_mm;
  bool linked;
};
LOBOLE_RESULT(BeamFrameJoint, members, kind, at_mm, eccentricity_mm, linked)

struct BeamFrameUnattached {
  std::string member;
  std::string end;
  remote::Nullable<double> nearest_path_mm;
};
LOBOLE_RESULT(BeamFrameUnattached, member, end, nearest_path_mm)

struct BeamFrameNotModelled {
  std::string body;
  std::string why;
};
LOBOLE_RESULT(BeamFrameNotModelled, body, why)

struct BeamFrame {
  std::vector<BeamFrameMember> members;
  std::vector<BeamFrameJoint> joints;
  std::vector<BeamFrameUnattached> unattached;
  std::vector<BeamFrameNotModelled> not_modelled;
  double mass_kg;
  double path_mass_kg;
  std::string mass_basis;
};
LOBOLE_RESULT(BeamFrame, members, joints, unattached, not_modelled, mass_kg,
              path_mass_kg, mass_basis)

struct BeamMemberPeakRow {
  std::string name;
  double axial_n;
  double axial_max_n;
  double axial_min_n;
  double shear_n;
  double torque_nmm;
  double moment_nmm;
  double axial_stress_mpa;
  double bending_stress_mpa;
  double combined_stress_mpa;
  double at_mm;
  double fibre_stress_mpa;
  double fibre_at_mm;
  remote::Nullable<double> factor_of_safety;
  // What it uses of what its case allows; at or under 1 it holds.
  remote::Nullable<double> stress_ratio;
  remote::Nullable<double> buckling_ratio;
  double buckling_length_mm;
  double strain_energy_mj;
};
LOBOLE_RESULT(BeamMemberPeakRow, name, axial_n, axial_max_n, axial_min_n,
              shear_n, torque_nmm, moment_nmm, axial_stress_mpa,
              bending_stress_mpa, combined_stress_mpa, at_mm, fibre_stress_mpa,
              fibre_at_mm, factor_of_safety, stress_ratio, buckling_ratio,
              buckling_length_mm, strain_energy_mj)

struct BeamReactionRow {
  uint64_t load;
  std::array<double, 3> force_n;
  std::array<double, 3> moment_nmm;
};
LOBOLE_RESULT(BeamReactionRow, load, force_n, moment_nmm)

struct BeamNodeDisplacement {
  std::array<double, 3> at_mm;
  std::array<double, 3> displacement_mm;
  std::array<double, 3> rotation_rad;
};
LOBOLE_RESULT(BeamNodeDisplacement, at_mm, displacement_mm, rotation_rad)

struct BeamLoadPointsRow {
  uint64_t load;
  std::string type;
  std::vector<BeamNodeDisplacement> points;
};
LOBOLE_RESULT(BeamLoadPointsRow, load, type, points)

struct BeamRotationProbe {
  double rotation_deg;
  size_t nodes;
  double farthest_point_from_its_node_mm;
  std::optional<double> torque_nm;
  remote::Nullable<double> torsional_stiffness_nm_per_deg;
  std::optional<std::string> why_no_stiffness;
};
LOBOLE_RESULT(BeamRotationProbe, rotation_deg, nodes,
              farthest_point_from_its_node_mm, torque_nm,
              torsional_stiffness_nm_per_deg, why_no_stiffness)

struct BeamCaseResult {
  std::string name;
  // What the case allows: null for each member's own yield.
  remote::Nullable<double> allowable_mpa;
  double buckling_safety_factor;
  std::vector<BeamMemberPeakRow> members;
  double max_combined_stress_mpa;
  std::string max_at;
  double max_fibre_stress_mpa;
  std::string max_fibre_at;
  double max_displacement_mm;
  std::vector<BeamReactionRow> reactions;
  std::vector<BeamLoadPointsRow> load_points;
  double residual;
  std::optional<std::vector<BeamNodeDisplacement>> nodes;
  std::optional<BeamRotationProbe> rotation;
};
LOBOLE_RESULT(BeamCaseResult, name, allowable_mpa, buckling_safety_factor,
              members, max_combined_stress_mpa, max_at, max_fibre_stress_mpa,
              max_fibre_at, max_displacement_mm, reactions, load_points,
              residual, nodes, rotation)

struct BeamStudyResult {
  std::string type;
  std::string model;
  std::string solver;
  double solve_seconds;
  bool stale;
  size_t nodes;
  size_t elements;
  int dof;
  double max_von_mises;
  std::string max_vm_body;
  std::array<double, 3> max_vm_at;
  double max_displacement;
  std::array<double, 3> max_disp_at;
  std::optional<BeamInHouseAgreement> in_house_agreement;
  BeamFrame frame;
  std::vector<BeamCaseResult> cases;
  std::optional<std::vector<std::string>> members_asked;
  std::vector<std::string> not_checked;
  Receipt receipt;
};
LOBOLE_RESULT(BeamStudyResult, type, model, solver, solve_seconds, stale, nodes,
              elements, dof, max_von_mises, max_vm_body, max_vm_at,
              max_displacement, max_disp_at, in_house_agreement, frame, cases,
              members_asked, not_checked, receipt)

// --- size_members ------------------------------------------------------------

// A member over, or nearest to, what a case allows it: `ratio` at or under 1
// holds.
struct SizingVerdictRow {
  std::string member;
  // stress | buckling
  std::string kind;
  double ratio;
  std::string simulation;
  uint64_t study;
  std::optional<std::string> case_;
  // its ladder has nothing above its size
  std::optional<bool> at_top;
};
LOBOLE_RESULT(SizingVerdictRow, member, kind, ratio, simulation, study, case_,
              at_top)

// One step up a ladder and what asked for it.
struct SizingStepRow {
  std::vector<std::string> members;
  std::string from;
  std::string to;
  // stress | buckling | relief | stiffness
  std::string why;
  std::optional<SizingVerdictRow> because;
  std::optional<uint64_t> requirement;
};
LOBOLE_RESULT(SizingStepRow, members, from, to, why, because, requirement)

struct SizingRoundRow {
  double max_ratio;
  // in the targets' order
  std::optional<std::vector<double>> stiffness;
  std::vector<SizingStepRow> steps;
};
LOBOLE_RESULT(SizingRoundRow, max_ratio, stiffness, steps)

struct SizingGroupRow {
  std::vector<std::string> members;
  std::string before;
  std::string after;
  double od_mm;
  double wall_mm;
  SizingVerdictRow worst;
  // its last step; absent: never stepped
  std::optional<SizingStepRow> set_by;
};
LOBOLE_RESULT(SizingGroupRow, members, before, after, od_mm, wall_mm, worst,
              set_by)

struct SizingTargetRow {
  uint64_t requirement;
  std::string name;
  std::optional<std::string> case_;
  double value;
  std::string unit;
  double bound;
  bool met;
};
LOBOLE_RESULT(SizingTargetRow, requirement, name, case_, value, unit, bound,
              met)

struct SizingPartRow {
  uint64_t part;
  std::string name;
  double mass_before_kg;
  double mass_after_kg;
};
LOBOLE_RESULT(SizingPartRow, part, name, mass_before_kg, mass_after_kg)

struct SizeMembersAnswer {
  uint64_t job;
  // async: the job runs
  std::optional<bool> started;
  std::optional<bool> running;
  std::optional<double> fraction;
  std::optional<std::string> label;
  std::optional<bool> feasible;
  std::optional<std::string> stopped_by;
  std::optional<bool> cancelled;
  std::optional<std::vector<SizingVerdictRow>> over;
  std::optional<std::vector<SizingGroupRow>> groups;
  std::optional<std::vector<SizingTargetRow>> stiffness;
  std::optional<std::vector<SizingPartRow>> parts;
  std::optional<std::vector<std::string>> not_judged;
  std::optional<std::vector<SizingRoundRow>> rounds;
  std::optional<bool> applied;
  std::optional<std::string> not_applied;
  std::optional<ProjectRegenSummary> regen;
  std::optional<std::vector<RequirementChange>> requirements;
  std::optional<double> seconds;
};
LOBOLE_RESULT(SizeMembersAnswer, job, started, running, fraction, label,
              feasible, stopped_by, cancelled, over, groups, stiffness, parts,
              not_judged, rounds, applied, not_applied, regen, requirements,
              seconds)

// --- run_study, study_results ------------------------------------------------

struct SimConvergenceRefinement {
  std::string body;
  int face;
  double size_mm;
};
LOBOLE_RESULT(SimConvergenceRefinement, body, face, size_mm)

struct SimConvergencePeak {
  std::string body;
  std::string quantity;
  bool away_from_support_edge;
  double mpa;
};
LOBOLE_RESULT(SimConvergencePeak, body, quantity, away_from_support_edge, mpa)

struct SimConvergenceStep {
  std::vector<SimConvergenceRefinement> refined;
  size_t nodes;
  double seconds;
  std::vector<SimConvergencePeak> peaks;
};
LOBOLE_RESULT(SimConvergenceStep, refined, nodes, seconds, peaks)

struct SimConvergence {
  std::string status;
  std::optional<std::string> why;
  std::optional<std::string> reason;
  std::optional<bool> converged;
  std::optional<std::string> stopped;
  std::optional<double> stopped_seconds;
  std::optional<double> last_change_pct;
  std::optional<std::array<double, 3>> layer_normal;
  std::optional<std::vector<SimConvergenceStep>> steps;
};
LOBOLE_RESULT(SimConvergence, status, why, reason, converged, stopped,
              stopped_seconds, last_change_pct, layer_normal, steps)

struct SimNonlinearPoint {
  double factor;
  double max_displacement_mm;
};
LOBOLE_RESULT(SimNonlinearPoint, factor, max_displacement_mm)

struct SimNonlinearEquilibrium {
  double residual_criterion;
  double imbalance;
  double tolerance;
};
LOBOLE_RESULT(SimNonlinearEquilibrium, residual_criterion, imbalance, tolerance)

struct SimNonlinearPlasticity {
  bool unloaded;
  double strain_limit;
  bool collapsed;
  std::optional<std::array<double, 2>> collapse_bracket;
};
LOBOLE_RESULT(SimNonlinearPlasticity, unloaded, strain_limit, collapsed,
              collapse_bracket)

struct SimNonlinearSnapped {
  double from_factor;
  double to_factor;
};
LOBOLE_RESULT(SimNonlinearSnapped, from_factor, to_factor)

struct SimNonlinearBody {
  double factor;
  int increments;
  int ccx_runs;
  std::vector<SimNonlinearPoint> curve;
  SimNonlinearEquilibrium equilibrium;
  std::optional<remote::Nullable<double>> first_yield_factor;
  bool large_deformation;
  std::optional<double> stabilization;
  std::optional<SimNonlinearPlasticity> plasticity;
  std::optional<SimNonlinearSnapped> snapped;
  std::optional<double> max_factor;
  std::optional<double> linear_factor;
  std::optional<double> imperfection_mm;
  std::optional<std::string> imperfection;
  std::optional<double> deflection_limit_mm;
  std::optional<std::string> peak_at;
  std::optional<remote::Nullable<double>> peak_factor;
  std::optional<std::string> why_none;
  std::optional<std::array<double, 2>> peak_bracket;
};
LOBOLE_RESULT(SimNonlinearBody, factor, increments, ccx_runs, curve,
              equilibrium, first_yield_factor, large_deformation, stabilization,
              plasticity, snapped, max_factor, linear_factor, imperfection_mm,
              imperfection, deflection_limit_mm, peak_at, peak_factor, why_none,
              peak_bracket)

struct SimCoarseWall {
  std::string body;
  int face;
  double wall_mm;
  double element_mm;
  double radius_mm;
  double measure;
  double trusted_element_mm;
  std::array<double, 3> at_mm;
  std::optional<std::string> element;
};
LOBOLE_RESULT(SimCoarseWall, body, face, wall_mm, element_mm, radius_mm,
              measure, trusted_element_mm, at_mm, element)

struct TopoStudyCase {
  std::string name;
  double weight;
  double compliance;
};
LOBOLE_RESULT(TopoStudyCase, name, weight, compliance)

struct TopoStudyKeepOut {
  std::string what;
  int tets;
  double volume_mm3;
};
LOBOLE_RESULT(TopoStudyKeepOut, what, tets, volume_mm3)

struct TopoStudyIslands {
  double threshold;
  int components;
  int tets;
  double volume_mm3;
  std::vector<int> keep_faces;
  bool load_path_broken;
};
LOBOLE_RESULT(TopoStudyIslands, threshold, components, tets, volume_mm3,
              keep_faces, load_path_broken)

struct ModalModeRow {
  double frequency_hz;
  bool rigid;
  std::array<double, 3> effective_mass_kg;
  std::optional<std::array<double, 3>> mass_fraction;
};
LOBOLE_RESULT(ModalModeRow, frequency_hz, rigid, effective_mass_kg,
              mass_fraction)

struct ModalBodyResult {
  std::string body;
  std::vector<double> frequencies_hz;
  std::vector<ModalModeRow> modes;
  std::optional<double> mass_kg;
  std::optional<std::array<double, 3>> effective_mass_fraction;
  std::optional<int> rigid_modes;
  std::optional<SimShellBodyResult> shell;
};
LOBOLE_RESULT(ModalBodyResult, body, frequencies_hz, modes, mass_kg,
              effective_mass_fraction, rigid_modes, shell)

struct SimPointPeak {
  double value;
  std::array<double, 3> at;
};
LOBOLE_RESULT(SimPointPeak, value, at)

struct SimBodyPeak {
  double value;
  std::array<double, 3> at;
  std::string body;
};
LOBOLE_RESULT(SimBodyPeak, value, at, body)

struct ThermalHeatFlowRow {
  uint64_t load;
  std::string type;
  double watts_out;
};
LOBOLE_RESULT(ThermalHeatFlowRow, load, type, watts_out)

struct ThermalBalance {
  double in_w;
  double out_w;
  double imbalance_w;
};
LOBOLE_RESULT(ThermalBalance, in_w, out_w, imbalance_w)

struct ThermalBodyResult {
  std::string body;
  SimPointPeak max_temperature_c;
  SimPointPeak min_temperature_c;
  SimPointPeak max_heat_flux_w_m2;
  std::vector<ThermalHeatFlowRow> flows;
  ThermalBalance balance;
  std::optional<double> temperature_margin_k;
  std::optional<double> service_max_c;
  std::optional<std::string> service_basis;
  std::optional<bool> bulk_conductivity;
};
LOBOLE_RESULT(ThermalBodyResult, body, max_temperature_c, min_temperature_c,
              max_heat_flux_w_m2, flows, balance, temperature_margin_k,
              service_max_c, service_basis, bulk_conductivity)

struct ThermalMarginSummary {
  double value;
  std::string body;
  double service_max_c;
  std::string basis;
};
LOBOLE_RESULT(ThermalMarginSummary, value, body, service_max_c, basis)

struct CalculixResidual {
  double residual;
  double residual_floor;
  double energy_residual;
};
LOBOLE_RESULT(CalculixResidual, residual, residual_floor, energy_residual)

struct BucklingKnockdown {
  double value;
  std::string class_;
  std::optional<int> face;
  std::optional<double> radius_mm;
  std::optional<double> wall_mm;
};
LOBOLE_RESULT(BucklingKnockdown, value, class_, face, radius_mm, wall_mm)

struct BucklingBaseState {
  double max_von_mises_mpa;
  double max_displacement_mm;
};
LOBOLE_RESULT(BucklingBaseState, max_von_mises_mpa, max_displacement_mm)

struct BucklingModeAtEdge {
  uint64_t load;
  std::string type;
  int face;
};
LOBOLE_RESULT(BucklingModeAtEdge, load, type, face)

struct BucklingBodyResult {
  std::string body;
  std::vector<double> buckling_factors;
  remote::Nullable<double> buckling_factor;
  BucklingKnockdown knockdown;
  remote::Nullable<double> yield_factor;
  remote::Nullable<double> interlayer_factor;
  remote::Nullable<double> governing_factor;
  BucklingBaseState base_state;
  std::optional<std::string> interlayer_from;
  std::optional<std::string> why_none;
  std::optional<BucklingModeAtEdge> mode_at_load_edge;
  std::optional<int> wall_layers;
  std::optional<std::string> through_thickness;
};
LOBOLE_RESULT(BucklingBodyResult, body, buckling_factors, buckling_factor,
              knockdown, yield_factor, interlayer_factor, governing_factor,
              base_state, interlayer_from, why_none, mode_at_load_edge,
              wall_layers, through_thickness)

struct StaticReactionRow {
  uint64_t support;
  std::string type;
  std::array<double, 3> force_n;
  std::optional<std::array<double, 3>> moment_n_mm;
  std::optional<double> contact_area_mm2;
  std::optional<double> face_area_mm2;
};
LOBOLE_RESULT(StaticReactionRow, support, type, force_n, moment_n_mm,
              contact_area_mm2, face_area_mm2)

struct StaticCaseReactionRow : StaticReactionRow {
  std::string body;
};
LOBOLE_RESULT_EXTENDS(StaticCaseReactionRow, StaticReactionRow, body)

struct StaticSupportEdgePeak {
  uint64_t support;
  std::string type;
  double max_von_mises_away_mpa;
  std::array<double, 3> away_at;
  std::optional<double> factor_of_safety_away;
  std::optional<double> max_across_layers_away_mpa;
  std::optional<std::array<double, 3>> across_layers_away_at;
  std::optional<std::string> governing;
};
LOBOLE_RESULT(StaticSupportEdgePeak, support, type, max_von_mises_away_mpa,
              away_at, factor_of_safety_away, max_across_layers_away_mpa,
              across_layers_away_at, governing)

struct StaticContactResult {
  std::optional<uint64_t> occurrence;
  std::optional<uint64_t> support;
  std::string kind;
  std::string name;
  double friction;
  double penalty_mpa_per_mm;
  double area_mm2;
  double closed_area_mm2;
  double open_area_mm2;
  std::array<double, 3> force_n;
  std::array<double, 3> moment_n_mm;
  double normal_force_n;
  double shear_force_n;
  double max_pressure_mpa;
  double mean_pressure_mpa;
};
LOBOLE_RESULT(StaticContactResult, occurrence, support, kind, name, friction,
              penalty_mpa_per_mm, area_mm2, closed_area_mm2, open_area_mm2,
              force_n, moment_n_mm, normal_force_n, shear_force_n,
              max_pressure_mpa, mean_pressure_mpa)

struct StaticBodyResult {
  std::string body;
  double max_von_mises_mpa;
  double max_displacement_mm;
  std::optional<SimShellBodyResult> shell;
  std::optional<std::vector<StaticReactionRow>> reactions;
  std::optional<SimNonlinearBody> nonlinear;
  std::optional<double> max_plastic_strain;
  std::optional<double> max_residual_displacement_mm;
  std::optional<std::vector<StaticContactResult>> contacts;
  std::optional<double> factor_of_safety;
  std::optional<std::array<double, 3>> factor_of_safety_at_mm;
  std::optional<double> max_principal_mpa;
  std::optional<double> max_principal_strain_pct;
  std::optional<double> max_across_layers_strain_pct;
  std::optional<double> max_across_layers_mpa;
  std::optional<StaticSupportEdgePeak> peak_at_support_edge;
  std::optional<double> interlayer_factor_of_safety;
};
LOBOLE_RESULT(StaticBodyResult, body, max_von_mises_mpa, max_displacement_mm,
              shell, reactions, nonlinear, max_plastic_strain,
              max_residual_displacement_mm, contacts, factor_of_safety,
              factor_of_safety_at_mm, max_principal_mpa,
              max_principal_strain_pct, max_across_layers_strain_pct,
              max_across_layers_mpa, peak_at_support_edge,
              interlayer_factor_of_safety)

struct StaticFactorAt {
  std::array<double, 3> at_mm;
  std::string body;
  std::string criterion;
};
LOBOLE_RESULT(StaticFactorAt, at_mm, body, criterion)

struct StaticBalanceForce {
  std::array<double, 3> force_n;
};
LOBOLE_RESULT(StaticBalanceForce, force_n)

struct StaticInHouseCompared {
  std::string input_hash;
  double max_displacement_rel;
  double max_von_mises_rel;
};
LOBOLE_RESULT(StaticInHouseCompared, input_hash, max_displacement_rel,
              max_von_mises_rel)

struct StaticInHouseSkipped {
  std::string input_hash;
  std::string not_compared;
};
LOBOLE_RESULT(StaticInHouseSkipped, input_hash, not_compared)

struct StaticNonlinearSummary {
  std::string kind;
  std::optional<remote::Nullable<double>> peak_factor;
  std::optional<remote::Nullable<double>> governing_factor;
  std::optional<std::string> peak_at;
  std::optional<std::string> body;
  std::optional<std::string> why_none;
  std::optional<double> collapse_factor;
  std::optional<std::array<double, 2>> collapse_bracket;
};
LOBOLE_RESULT(StaticNonlinearSummary, kind, peak_factor, governing_factor,
              peak_at, body, why_none, collapse_factor, collapse_bracket)

struct StaticTemperatureSummary {
  double min_c;
  double max_c;
  double stress_free_c;
  std::optional<uint64_t> from_study;
};
LOBOLE_RESULT(StaticTemperatureSummary, min_c, max_c, stress_free_c, from_study)

// A screw the study preloads (docs/simulation/README.md#bolt-preload): its
// preload, its tension in the case, its stiffness and the clamped parts'
// as the solve found them, and the joint constant k_b / (k_b + k_m).
struct StaticBoltRow {
  uint64_t fastener;
  std::string fastener_name;
  double preload_n;
  double force_n;
  double stiffness_n_mm;
  double member_stiffness_n_mm;
  double joint_constant;
};
LOBOLE_RESULT(StaticBoltRow, fastener, fastener_name, preload_n, force_n,
              stiffness_n_mm, member_stiffness_n_mm, joint_constant)

struct StaticCaseResult {
  std::string name;
  SimPointPeak max_displacement_mm;
  SimPointPeak max_von_mises_mpa;
  std::optional<double> factor_of_safety;
  std::optional<StaticSupportEdgePeak> peak_at_support_edge;
  std::optional<std::vector<StaticCaseReactionRow>> reactions;
  std::optional<StaticBalanceForce> reaction_total;
  std::optional<StaticBalanceForce> applied_total;
  std::optional<std::vector<StaticBoltRow>> bolts;
};
LOBOLE_RESULT(StaticCaseResult, name, max_displacement_mm, max_von_mises_mpa,
              factor_of_safety, peak_at_support_edge, reactions, reaction_total,
              applied_total, bolts)

struct StaticShapeSummary {
  uint64_t from;
  bool whole;
  double threshold;
  double volume_mm3;
  int dropped_tets;
  double threshold_lowered_from;
};
LOBOLE_RESULT(StaticShapeSummary, from, whole, threshold, volume_mm3,
              dropped_tets, threshold_lowered_from)

// run_study and study_results: an async job started (`started`, `job`,
// `running`, `kind`, `outlives_client`), or the solved/reused study summary
// for topology, beam, modal, thermal, buckling, or static.
struct StudyResultAnswer {
  std::optional<bool> started;
  std::optional<bool> running;
  std::optional<uint64_t> job;
  std::optional<std::string> kind;
  std::optional<bool> outlives_client;
  std::optional<bool> reused;
  std::optional<std::string> input_hash;
  std::optional<std::vector<SimCoarseWall>> coarse_walls;
  std::optional<std::string> type;
  std::optional<std::string> model;
  std::optional<size_t> nodes;
  std::optional<size_t> elements;
  std::optional<bool> stale;
  std::optional<std::string> solver;
  std::optional<double> solve_seconds;
  std::optional<CalculixResidual> calculix;
  std::optional<std::variant<BeamInHouseAgreement, StaticInHouseCompared,
                             StaticInHouseSkipped>>
      in_house_agreement;
  std::optional<SimConvergence> convergence;
  std::optional<std::vector<SimStudyParticipant>> participants;
  std::optional<std::vector<std::string>> notes;
  std::optional<std::vector<std::string>> warnings;
  std::optional<Receipt> receipt;
  std::optional<int> iterations;
  std::optional<bool> converged;
  std::optional<bool> cancelled;
  std::optional<double> volume_fraction;
  std::optional<double> compliance;
  std::optional<std::vector<TopoStudyKeepOut>> keep_outs;
  std::optional<TopoStudyIslands> islands;
  std::optional<int> dof;
  std::optional<double> max_von_mises;
  std::optional<std::string> max_vm_body;
  std::optional<std::array<double, 3>> max_vm_at;
  std::optional<double> max_displacement;
  std::optional<std::array<double, 3>> max_disp_at;
  std::optional<BeamFrame> frame;
  std::optional<std::vector<std::string>> members_asked;
  std::optional<std::vector<std::string>> not_checked;
  std::optional<bool> free;
  // A thermal result's peaks; null when the study solved no body.
  std::optional<remote::Nullable<SimBodyPeak>> max_temperature_c;
  std::optional<remote::Nullable<SimBodyPeak>> min_temperature_c;
  std::optional<remote::Nullable<SimBodyPeak>> max_heat_flux_w_m2;
  std::optional<ThermalMarginSummary> temperature_margin_k;
  std::optional<remote::Nullable<double>> buckling_factor;
  std::optional<remote::Nullable<double>> governing_factor;
  std::optional<std::string> why_none;
  std::optional<double> factor_of_safety;
  std::optional<SimBodyPeak> max_von_mises_mpa;
  std::optional<SimBodyPeak> max_displacement_mm;
  std::optional<StaticFactorAt> factor_of_safety_at;
  std::optional<SimLaminateGoverning> laminate_governing;
  std::optional<StaticBalanceForce> reaction_total;
  std::optional<StaticBalanceForce> applied_total;
  std::optional<SimBodyPeak> max_plastic_strain;
  std::optional<SimBodyPeak> max_residual_displacement_mm;
  std::optional<StaticSupportEdgePeak> peak_at_support_edge;
  std::optional<StaticNonlinearSummary> nonlinear;
  std::optional<StaticTemperatureSummary> temperature;
  std::optional<SimBodyPeak> max_principal_mpa;
  std::optional<SimBodyPeak> max_principal_strain_pct;
  std::optional<SimBodyPeak> max_across_layers_strain_pct;
  std::optional<std::array<double, 3>> layer_normal;
  std::optional<SimBodyPeak> max_across_layers_mpa;
  std::optional<double> interlayer_factor_of_safety;
  std::optional<StaticShapeSummary> shape;
  // A study with no load cases: its preloaded screws (each case's otherwise).
  std::optional<std::vector<StaticBoltRow>> bolts;
  std::optional<std::variant<
      std::vector<StaticBodyResult>, std::vector<ModalBodyResult>,
      std::vector<ThermalBodyResult>, std::vector<BucklingBodyResult>>>
      bodies;
  std::optional<
      std::variant<std::vector<StaticCaseResult>, std::vector<BeamCaseResult>,
                   std::vector<TopoStudyCase>>>
      cases;
};
LOBOLE_RESULT(StudyResultAnswer, started, running, job, kind, outlives_client,
              reused, input_hash, coarse_walls, type, model, nodes, elements,
              stale, solver, solve_seconds, calculix, in_house_agreement,
              convergence, participants, notes, warnings, receipt, iterations,
              converged, cancelled, volume_fraction, compliance, keep_outs,
              islands, dof, max_von_mises, max_vm_body, max_vm_at,
              max_displacement, max_disp_at, frame, members_asked, not_checked,
              free, max_temperature_c, min_temperature_c, max_heat_flux_w_m2,
              temperature_margin_k, buckling_factor, governing_factor, why_none,
              factor_of_safety, max_von_mises_mpa, max_displacement_mm,
              factor_of_safety_at, laminate_governing, reaction_total,
              applied_total, max_plastic_strain, max_residual_displacement_mm,
              peak_at_support_edge, nonlinear, temperature, max_principal_mpa,
              max_principal_strain_pct, max_across_layers_strain_pct,
              layer_normal, max_across_layers_mpa, interlayer_factor_of_safety,
              shape, bolts, bodies, cases)

// --- adopt_results -----------------------------------------------------------

struct AdoptResultRow {
  uint64_t document;
  std::optional<uint64_t> simulation;
  uint64_t study;
  std::string name;
  remote::Nullable<std::string> input_hash;
  bool adopted;
  std::optional<std::string> from;
};
LOBOLE_RESULT(AdoptResultRow, document, simulation, study, name, input_hash,
              adopted, from)

struct AdoptResultsAnswer {
  std::vector<AdoptResultRow> studies;
};
LOBOLE_RESULT(AdoptResultsAnswer, studies)

} // namespace remote
