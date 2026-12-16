// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Shell elements (docs/simulation/README.md#shell-studies): a thin wall
// modelled as its mid-surface with a thickness, six degrees of freedom a
// node. Its own structure beside FemMesh, which is tet10 only and has no
// rotation.
//
// The element is a flat three-node triangle: a Reissner-Mindlin plate
// (linear deflection and rotations, the transverse shear tied at the edge
// midpoints as MITC3 ties it, and stabilised as Lyly, Stenberg and Vihinen
// stabilise it so a thin plate does not lock) beside Allman's membrane with
// drilling rotations (the quadratic membrane field the corner rotations
// give, plus a small penalty that ties each corner's drilling rotation to
// the membrane's own). A curved shell is facets of it.
//
// The section is stated as its stiffness matrices (membrane A, coupling B,
// bending D, transverse shear S) and its mass, so a laminate's (classical
// laminate theory) is a section like an isotropic plate's.
//
// Units: mm, N, MPa, N*mm, tonne/mm^3. Every node carries six DOF: three
// translations, then three rotations (radians), world axes.

#include "core/fem/FemSolver.h"

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace fem::shell {

// The program a shell solve names as its solver.
inline constexpr const char* kShellSolverName =
    "cpu (shell, Eigen SimplicialLDLT)";

// An orthotropic ply's material in its own axes (1 along the fibre, 2
// across it in the ply, 3 through it): moduli in MPa, density in t/mm^3,
// and its strengths in MPa when it states them (all five, or none).
struct PlyMaterial {
  std::string name;
  double e1 = 0.0, e2 = 0.0, g12 = 0.0, nu12 = 0.0, g13 = 0.0, g23 = 0.0;
  double density = 0.0;
  bool strengths = false;
  double xt = 0.0, xc = 0.0, yt = 0.0, yc = 0.0, s12 = 0.0;
  // A core's transverse shear strengths along its 1 axis (L) and across it
  // (W), MPa, and its flatwise modulus (MPa, 0 = not stated)
  // (docs/simulation/README.md#a-cores-strength).
  bool coreStrengths = false;
  double tauL = 0.0, tauW = 0.0;
  double e3 = 0.0;
};

// One ply of a laminate: its material (an index into
// Section::plyMaterials), thickness and fibre angle from the section's
// reference direction, positive about the shell's top normal.
struct Ply {
  int material = 0;
  double thicknessMm = 0.0;
  double angleDeg = 0.0;
  bool core = false; // a sandwich's core: it alone carries the shear
};

// A section's stiffness and mass per unit area. Strains are the
// mid-surface's membrane strain (exx, eyy, gxy) and curvature (kxx, kyy,
// 2kxy), in the element's own axes; transverse shear (gxz, gyz).
// N = A e + B k, M = B e + D k, Q = S g.
struct Section {
  double thicknessMm = 0.0;
  std::array<double, 9> A{}, B{}, D{}; // row-major 3x3
  std::array<double, 4> S{};           // row-major 2x2
  double massPerArea = 0.0;            // t/mm^2 (rho t)
  double rotaryPerArea = 0.0;          // t (rho t^3 / 12)
  // The plane-stress stiffness of the material at the surfaces, for the
  // stresses recovered there (an isotropic section's one material).
  std::array<double, 9> Q{};
  Material material;
  // A laminate (docs/simulation/README.md#laminates): its plies bottom (the
  // wall's far side) to top (the picked side), z from the mid-surface, and
  // the world direction its angles are measured from, projected onto each
  // element. A, B, D and S above are then the laminate's in the reference
  // direction's axes; each element turns them into its own.
  std::vector<PlyMaterial> plyMaterials;
  std::vector<Ply> plies;
  glm::dvec3 reference{1.0, 0.0, 0.0};
  bool Layered() const { return !plies.empty(); }
  // An isotropic plate of `m` and thickness `t`: the shear factor 5/6.
  static Section Isotropic(const Material& m, double t);
  // A laminate by classical laminate theory: A, B, D summed over the plies
  // and the transverse shear 5/6 of the plies' own -- or, with a ply marked
  // core, a sandwich's: the core's G (turned by its angle) times d^2 / c,
  // d the distance between the faces' centroids and c the core's
  // thickness (Allen 1969), the faces' shear left out. Its thickness is
  // the plies'.
  static Section Laminate(std::vector<PlyMaterial> materials,
                          std::vector<Ply> plies, const glm::dvec3& reference);
};

// A ply's plane-stress stiffness in its own axes (Q11 Q12 0; Q12 Q22 0; 0 0
// Q66), and turned by `angleRad` into the axes it lies at that angle from:
// Q-bar = T^T Q T, T taking an engineering strain into the ply's axes.
std::array<double, 9> PlyStiffness(const PlyMaterial& m);
std::array<double, 9> PlyStiffnessAt(const PlyMaterial& m, double angleRad);
// The strain (exx, eyy, gxy) in axes at `angleRad`: (e11, e22, g12).
std::array<double, 3> StrainToPly(const std::array<double, 3>& e,
                                  double angleRad);

// A ply's failure indices under its stress (s1, s2, t12, MPa): the max
// stress criterion's largest ratio and which (fibre_tension,
// fibre_compression, matrix_tension, matrix_compression, shear), and Tsai-Wu
// (F12 = -1/2 sqrt(F11 F22)) as the inverse of its strength ratio, so both
// read 1 at failure and scale with the load.
struct PlyFailure {
  double maxStress = 0.0;
  const char* mode = "";
  double tsaiWu = 0.0;
};
PlyFailure PlyFailureOf(const PlyMaterial& m, double s1, double s2, double t12);

// A node carried by another as on a rigid link: its six DOF follow
// `master`'s, u_s = u_m + theta_m x (x_s - x_m) and theta_s = theta_m
// (eliminated, not penalised: no stiffness to pick). Two walls the solid
// joins across a narrow rim the model does not mesh (a skin's upper and
// lower sides at a filled trailing edge). A slave is never a master, nor
// held.
struct Tie {
  int slave = 0;
  int master = 0;
};

// The shell model: its mid-surface triangulated. `normals` point to the
// side the wall was picked on (its top), unit, one a node; each element is
// oriented by them.
// Solid tet10 elements in the same model: a solid body the shell is tied
// to (docs/simulation/README.md#a-shell-tied-to-a-solid). Their nodes are
// the model's from `firstNode` on, three DOF each (their rotations are not
// numbered, and carry nothing); each tet in FemMesh's node order.
struct Solid {
  int firstNode = -1; // -1: no solid elements
  std::vector<std::array<int, 10>> tets;
  std::vector<int> tetMaterial; // index into materials, one a tet
  std::vector<Material> materials;
  bool On() const { return firstNode >= 0 && !tets.empty(); }
};

struct Model {
  std::vector<glm::dvec3> nodes; // mm, the mid-surface
  std::vector<glm::dvec3> normals;
  std::vector<std::array<int, 3>> tris;
  std::vector<int> triSection; // index into sections, one an element
  std::vector<int> triFace;    // the B-Rep face, -1 when none
  std::vector<Section> sections;
  std::vector<Tie> ties;
  Solid solid;
  bool IsSolidNode(int n) const {
    return solid.firstNode >= 0 && n >= solid.firstNode;
  }
};

// Six DOF a node: ux, uy, uz, rx, ry, rz.
using Dof6 = std::array<double, 6>;

// A support: the node's DOF that are held at zero (world axes).
struct Hold {
  int node = 0;
  std::array<bool, 6> dof{};
};

// A force per length (N/mm) along the edge between nodes `a` and `b`.
struct EdgeLoad {
  int a = 0, b = 0;
  glm::dvec3 forcePerMm{0.0};
};

// One load case: forces (N) and moments (N mm) at nodes, forces along
// edges, a pressure on elements (MPa, along the element's normal: positive
// pushes against the top, from top to bottom), and gravity (mm/s^2).
struct Case {
  std::string name;
  std::vector<std::pair<int, Dof6>> nodal;
  std::vector<EdgeLoad> edges;
  std::vector<std::pair<int, double>> pressure; // (element, MPa)
  glm::dvec3 gravity{0.0};
};

// The surfaces a stress is read at: the top (the side the wall was picked
// on), the mid-surface, the bottom.
enum class Surface { Top, Mid, Bottom };

struct CaseResult {
  std::string name;
  std::vector<Dof6> u; // each node's six DOF
  // Per node, averaged from its elements by area: the stress tensor at the
  // top, mid-surface and bottom (world axes, Voigt xx yy zz xy yz zx, MPa)
  // and its von Mises.
  std::vector<Stress> top, mid, bottom;
  std::vector<double> vmTop, vmMid, vmBottom;
  // Per element: the membrane force (N/mm) and bending moment (N mm/mm)
  // resultants, in the element's axes (xx, yy, xy), and the transverse
  // shear force (N/mm).
  std::vector<std::array<double, 3>> membrane, bending;
  std::vector<std::array<double, 2>> shear;
  // Per node, what the supports exert on the shell there (N, N mm), the
  // internal force less the load; zero at a node nothing holds.
  std::vector<Dof6> reaction;
  // A laminate's plies (docs/simulation/README.md#laminates): for each
  // section, empty for an isotropic one, each ply's peaks over the elements
  // of that section, read in the ply's own axes at its bottom and top.
  // fem::PlyPeak, in the elements of that section.
  std::vector<std::vector<PlyPeak>> plies;
  // A sandwich's core and faces, per section like `plies`: empty for a
  // section with no core (docs/simulation/README.md#a-cores-strength).
  std::vector<std::optional<SandwichPeak>> sandwich;
  // The solid elements' stress at their nodes (model.solid), averaged by
  // element volume, indexed from solid.firstNode; empty without them.
  std::vector<Stress> solidStress;
  // What every load of the case adds up to (N, and about the origin N mm).
  glm::dvec3 appliedN{0.0};
  glm::dvec3 appliedMomentNmm{0.0};
  double residual = 0.0; // |K u - f| / |f| on the free DOF
};

// Another program's answer to a case (CalculiX's: docs/simulation/README.md
// #a-shell-study-on-calculix): every node's translation, and the force the
// supports exert at each node (N; zero where nothing holds). It prints no
// rotations: SolveStatic solves them, each free rotation with every
// translation held where it was given, and reads the stresses, and the
// moments a clamp exerts, from the element as for its own answer.
struct Given {
  std::vector<glm::dvec3> translation;
  std::vector<glm::dvec3> reactionN;
};

struct Options {
  // Past this many bytes the direct factor is refused before it is made
  // (its non-zeros counted exactly from the ordering); 0 = no limit.
  uint64_t factorLimitBytes = 0;
  // The limit is a share of the machine's free memory, not a caller's
  // figure: fem::MemoryRefusal::machine.
  bool factorLimitFromMachine = false;
  // One a case: the translations are these, not solved (a model with no
  // ties and no solid elements).
  const std::vector<Given>* given = nullptr;
  std::function<bool()> cancelled;
  // Reported what the factor will take, before it is made.
  std::function<void(uint64_t factorBytes, size_t dofs)> sized;
};

struct SolveStats {
  size_t dofs = 0; // free DOF
  uint64_t factorNonZeros = 0;
  uint64_t factorBytes = 0;
  double assembleSeconds = 0.0, factorSeconds = 0.0;
};

// The static answer for every case on one factor. Refused (nullopt,
// `error`) when the supports leave the shell a rigid motion (named), when
// the factor would not fit the limit, when an element is degenerate, when
// a tie is malformed (a slave tied twice, a master that is a slave, a held
// slave), or when an answer misses |K u - f| <= 1e-6 |f| (with
// `options.given`, on the rotations' rows).
std::optional<std::vector<CaseResult>>
SolveStatic(const Model& model, const std::vector<Hold>& holds,
            const std::vector<Case>& cases, std::string* error,
            const Options& options = {}, SolveStats* stats = nullptr);

// The lowest `numModes` natural modes: frequency and shape (six DOF a
// node, normalised to the largest translation 1), with the consistent mass
// of each section. `massKg` is the model's.
struct Mode {
  double frequencyHz = 0.0;
  std::vector<Dof6> shape;
  glm::dvec3 effectiveMassKg{0.0};
};
std::optional<std::vector<Mode>>
SolveModes(const Model& model, const std::vector<Hold>& holds, int numModes,
           std::string* error, const Options& options = {},
           double* massKg = nullptr, SolveStats* stats = nullptr);

// The rigid motion `holds` leave free, described ("free to move along (1,
// 0, 0)", "free to turn about an axis along ... through ..."); empty when
// they hold every one.
std::string FreeRigidMotion(const Model& model, const std::vector<Hold>& holds);

// Exposed for the tests: one element's 18x18 stiffness in world axes (DOF
// node-major, six a node), and its mass.
std::array<double, 324> ElementStiffness(const Model& model, int element);
std::array<double, 324> ElementMass(const Model& model, int element);

// The von Mises stress of a Voigt tensor.
double VonMises(const Stress& s);

} // namespace fem::shell
