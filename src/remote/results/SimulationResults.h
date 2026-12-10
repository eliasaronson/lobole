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

// A shell's laminate as set: `materials` is keyed by the names the caller
// gave its ply materials.
struct SimLayup {
  std::array<double, 3> reference_direction;
  remote::FreeObject materials;
  std::vector<SimLayupPly> plies;
};
LOBOLE_RESULT(SimLayup, reference_direction, materials, plies)

// A face of the planned shell and its wall (remote::ShellPlanJson).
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

} // namespace remote
