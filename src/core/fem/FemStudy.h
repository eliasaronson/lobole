// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// FEM study model: a document-level analysis definition (NOT a Feature). A
// Study consumes the finished bodies and produces no geometry, so it lives on
// Document as a sibling to the parameter table rather than in the regeneration
// history. Mesh and results are derived data (FemMesher.h, FemSolver.h): a
// run's result is saved beside its study with the hash of its inputs, cut to
// what is read back (fem::KeepWhatIsRead), and this configuration is what
// produces it.

#include "core/Conventions.h"
#include "core/ElementMap.h"
#include "core/ExprValue.h"
#include "core/Expression.h"
#include "core/fem/FemMesher.h"

#include <glm/glm.hpp>

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

class Document;
struct Body;
namespace CADMaterials {
struct MaterialProperties;
}

namespace fem {

// A boundary condition applied to one face (resolved through an ElementRef, the
// toponaming contract — a dangling ref is a study error, not a silent skip).
enum class LoadType {
  Fixed,    // zero all three DOF on the face's nodes
  Force,    // a total force vector (N) spread as uniform traction
  Pressure, // a scalar pressure (MPa) along the INWARD face normal: a
            // positive value pushes into the face
  Torque,   // a torque (N*mm) about an axis, as the traction
            // t = (T/J) a x (x - o), J = integral of r^2 dA over the face
  Remote,   // a force (N) acting at a point off the face, carried by the
            // face as F/A plus the linear traction that carries its moment
            // (docs/simulation/README.md#torque-and-remote-loads)
  Bearing,  // a total force (N) on a cylindrical face, the way a shaft or a
            // pin in it presses: a normal pressure over the half the force
            // pushes on, p0 cos(theta) from the direction, zero on the far
            // half (docs/simulation/README.md#bearing-loads)
  Pin,      // a support on a cylindrical face: a rigid pin on its axis that
            // holds the face radially and axially where the part presses on
            // it (compression only), free to turn unless fixRotation
            // (docs/simulation/README.md#pin-supports)
  Contact,  // a compression-only support solved on CalculiX
            // (docs/simulation/README.md#contact): the face rests on the
            // ground (a part study: the plane a flat face lies on) or on a
            // rigid occurrence (`contactWith`), which push it and never
            // pull, with `friction`
  // Supports that hold some directions and leave the rest free
  // (docs/simulation/README.md#rollers-held-directions-and-cylindrical-supports),
  // each held both ways, with no contact iteration:
  Roller,      // zero motion along the face's normal: a symmetry plane on a
               // flat face, a frictionless seat on a curved one
  Held,        // `hold`'s x, y, z of the world or of datum `frame`, each at
               // zero or at its `prescribedMm`
  Cylindrical, // on a cylindrical face: `hold`'s radial, tangential, axial
  // A thermal study's loads (docs/simulation/README.md#thermal), each
  // refused on any other analysis:
  Temperature,    // a face held at `temperatureC`
  HeatFlux,       // heat into a face: `powerW` in all, or `fluxWm2`
  Convection,     // a face cooled by a fluid: `filmWm2K` to `ambientC`
  HeatGeneration, // heat made through a body (`body`): `powerW` in all
  // A beam study's (docs/simulation/README.md#beam-studies), at points on
  // the frame (`pointsMm`, or a `joint`), each refused on a solid study:
  Pinned, // a support holding the point's three translations
  Moment, // a moment (N*mm) at the point, `magnitude` along `direction`
  Couple, // `magnitude` (N*mm) about the axis, as equal forces at the points
  // A force and a moment at `atMm` carried to the points by forces alone,
  // least norm (a bolt group: docs/simulation/README.md#a-spread-load).
  Spread,
  // What a reaction case of an assembly puts on the part through one mate
  // (docs/simulation/README.md#a-load-from-a-reaction-case): a remote load
  // on a solid study, a force and a moment at the joint point on a beam
  // study, made where the study is planned.
  MateReaction,
  // A placed screw's preload (docs/simulation/README.md#bolt-preload): the
  // screw (`occurrenceId`) is not meshed; its head and its nut or engaged
  // thread pull the parts it clamps together with `magnitude` N, or, when
  // none is stated (PreloadStated), with its own tightening. An assembly
  // study's, shared by every load case.
  Preload,
};
// Whose load a type is: a beam study's alone, or one both models take
// (fixed, force, held), anchored on a point on a beam study and a face on a
// solid one.
inline bool IsBeamOnlyLoad(LoadType t) {
  return t == LoadType::Pinned || t == LoadType::Moment ||
         t == LoadType::Couple || t == LoadType::Spread;
}
inline bool IsBeamLoad(LoadType t) {
  return IsBeamOnlyLoad(t) || t == LoadType::Fixed || t == LoadType::Force ||
         t == LoadType::Held || t == LoadType::MateReaction;
}
inline constexpr const char* kBeamLoadTypeNames =
    "fixed, pinned, held, force, moment, couple, spread, mate_reaction";
// The names of a beam support's six held DOF.
inline constexpr const char* kBeamDofNames[6] = {"x",  "y",  "z",
                                                 "rx", "ry", "rz"};
// A thermal study's load, not a structural one.
inline bool IsThermalLoad(LoadType t) {
  return t == LoadType::Temperature || t == LoadType::HeatFlux ||
         t == LoadType::Convection || t == LoadType::HeatGeneration;
}
// The lowest temperature there is, degrees C.
inline constexpr double kAbsoluteZeroC = -273.15;
// A support holds the part rather than loading it.
inline bool IsSupport(LoadType t) {
  return t == LoadType::Fixed || t == LoadType::Pin || t == LoadType::Pinned ||
         t == LoadType::Contact || t == LoadType::Roller ||
         t == LoadType::Held || t == LoadType::Cylindrical;
}
// A support held in each node's own frame, both ways: a roller, held
// directions or a cylindrical support.
inline bool IsFrameSupport(LoadType t) {
  return t == LoadType::Roller || t == LoadType::Held ||
         t == LoadType::Cylindrical;
}
// The names of `hold`'s three directions: a held support's, in its frame,
// and a cylindrical one's.
inline constexpr const char* kHeldAxisNames[3] = {"x", "y", "z"};
inline constexpr const char* kCylindricalAxisNames[3] = {"radial", "tangential",
                                                         "axial"};

// A per-face mesh size override (mm). size follows the value+expr convention:
// `size.expr` empty means `size` is a literal, else it is the evaluated result.
struct Refinement {
  ElementRef face;
  ExprValue size{0.0};
  uint64_t occurrenceId = 0; // assembly studies: whose face (0 on a part)
};

// Assembly studies (docs/simulation/README.md#assembly-studies): a study on
// an AssemblyDocument names OCCURRENCES, each in one role. Absent and rigid
// bracket the truth — a part left out is a lower bound on stiffness, the same
// part rigid an upper bound, and meshed the number between them.
enum class ParticipantRole {
  Meshed,  // a participant: meshed and solved, its own flexibility counts
  Rigid,   // a support: its contact patches are clamped on the parts it touches
  Ignored, // not in the analysis at all
  // Meshed AND glued (S2): one mesh spans it and the meshed occurrence where
  // they touch, so load crosses the joint and each keeps its own material.
  // Bonding is declared, not inferred — T-nuts, drivers and press fits are
  // not glue.
  Bonded,
  // Meshed SEPARATELY and in contact with the meshed occurrence where they
  // touch (docs/simulation/README.md#contact): it presses on it and may lift
  // off or slide, with `friction`. Solved on CalculiX.
  Contact,
};
struct Participant {
  uint64_t occurrenceId = 0; // a TOP-LEVEL occurrence of the assembly
  ParticipantRole role = ParticipantRole::Rigid;
  // Per-participant element size (mm; 0 = the study's global size): a 16 mm
  // panel and a 60 mm brace do not want one number. value+expr convention.
  ExprValue meshSize{0.0};
  // Contact only: the friction coefficient against the meshed occurrence
  // (unitless; 0 = frictionless).
  double friction = 0.0;
};
const char* ParticipantRoleToString(ParticipantRole role);
[[nodiscard]] bool ParticipantRoleFromString(const std::string& s,
                                             ParticipantRole& out);

// Part of a load's face (docs/simulation/README.md#loads-on-part-of-a-face):
// the face's mesh facets whose centroids lie in a band between two planes
// across `normal` (from <= n.p <= to, n the unit normal, mm), or within
// `radius` of a point. A seat on a shaft, a drum's bearing on an arbor: a
// load where the face is not its own face. Whole = the face, as ever.
struct LoadRegion {
  enum class Kind { Whole, Band, Sphere };
  Kind kind = Kind::Whole;
  glm::dvec3 normal{0.0}; // Band: the planes' normal (need not be unit)
  double fromMm = 0.0, toMm = 0.0;
  glm::dvec3 center{0.0}; // Sphere
  double radiusMm = 0.0;
  bool IsWhole() const { return kind == Kind::Whole; }
  // Is `p` (mm, the part's frame) in the region? Always, for Whole.
  bool Contains(const glm::dvec3& p) const;
  // Empty when the region can be applied; otherwise why not (a zero
  // normal, an empty band, a radius that is not positive).
  std::string Why() const;
  bool operator==(const LoadRegion&) const = default;
};

// One boundary condition. `magnitude` is N (Force, Remote, Bearing), MPa
// (Pressure) or
// N*mm (Torque), ignored for Fixed. `direction` is the force direction (Force
// and Remote; need not be normalized — it is normalized at solve time).
// Magnitude follows the value+ expr convention so it can read "bolt_preload
// * 1.5".
//
// On an assembly study every anchor is occurrence-qualified (`occurrenceId`,
// the job document's `{jobPartId, ElementRef}` shape), and a Fixed load may
// anchor on a CONTACT instead of a face: `contactWith` names the rigid
// occurrence, and the load clamps the patch the two share, re-derived every
// time the study meshes. The patch does not exist in either part, so there is
// no face to name; and an anchor that is re-derived survives a rebuild the
// way a mate on a frame does. `face` is empty for a contact anchor.
struct Load {
  uint64_t id = 0;
  LoadType type = LoadType::Fixed;
  ElementRef face;
  uint64_t occurrenceId = 0; // 0 on a part study
  // Fixed: clamped where this occurrence touches; Contact: resting on it.
  uint64_t contactWith = 0;
  ExprValue magnitude{0.0};
  // Down, for a load whose face could not be resolved. Every path that HAS a
  // face derives this from it (DefaultForceDirection): a force pushes into
  // the face you picked. "Down" comes from the world frame — a hand-written
  // axis here was once "down" in no coordinate system this app uses.
  glm::dvec3 direction = -conv::kWorldUp;
  // Torque only: the axis it turns about, a point on it and its direction
  // (mm; the part's coordinates, or the world's on an assembly study). A
  // zero direction means the face's own axis, which only a cylindrical face
  // has: anywhere else the axis is given or the load is refused. A positive
  // torque turns right-handed about the direction.
  glm::dvec3 axisOrigin{0.0};
  glm::dvec3 axisDirection{0.0};
  bool HasAxis() const { return glm::dot(axisDirection, axisDirection) > 0.0; }
  // Remote only: the point the force acts at (mm, same frame as the axis).
  // Required: a remote load without one is refused.
  glm::dvec3 point{0.0};
  bool hasPoint = false;
  // The load case this force or pressure belongs to, by name
  // (docs/topopt/README.md#load-cases). Empty on a study with no cases, and
  // always on a support: supports are shared by every case.
  std::string loadCase;
  // Part of the face only (v183); Whole, the face, as ever. A part study's.
  LoadRegion region;
  // A bearing load's axis is its cylindrical face's, kept in
  // axisOrigin/axisDirection once CompleteLoadGeometry has run (never
  // saved), and its `direction` lies across that axis.
  // Pin only: hold the tangential direction too, so the part cannot turn on
  // the pin (a keyed or pressed pin). The pin's axis is its face's, kept in
  // axisOrigin/axisDirection once CompleteLoadGeometry has run.
  bool fixRotation = false;
  // Contact only: the friction coefficient (unitless; 0 = frictionless).
  double friction = 0.0;
  // The thermal loads' quantities, as given (W, W/m^2, W/(m^2 K), degrees
  // C); NaN = not given, which ThermalRefusal names. Temperature:
  // temperatureC. HeatFlux: exactly one of powerW and fluxWm2.
  // Convection: filmWm2K and ambientC. HeatGeneration: powerW, through the
  // body named `body` (a part study; `face` is empty), or the occurrence's
  // (an assembly study).
  double temperatureC = std::numeric_limits<double>::quiet_NaN();
  double powerW = std::numeric_limits<double>::quiet_NaN();
  double fluxWm2 = std::numeric_limits<double>::quiet_NaN();
  double filmWm2K = std::numeric_limits<double>::quiet_NaN();
  double ambientC = std::numeric_limits<double>::quiet_NaN();
  std::string body;
  // Held and Cylindrical (docs/simulation/README.md
  // #rollers-held-directions-and-cylindrical-supports): which directions
  // are held -- a held support's x, y, z of `frame`, a cylindrical one's
  // radial, tangential, axial (kHeldAxisNames, kCylindricalAxisNames). A
  // roller holds its face's normal and uses none of these.
  std::array<bool, 3> hold{false, false, false};
  // Held only: each held direction's displacement (mm; 0 = held where it
  // is), value+expr. A static study's only.
  std::array<ExprValue, 3> prescribedMm{};
  bool Prescribes() const {
    for (int k = 0; k < 3; ++k)
      if (hold[k] && prescribedMm[k].value != 0.0)
        return true;
    return false;
  }
  // Held only: the Frame or datum feature whose axes x, y, z are (0 = the
  // world's).
  uint64_t frame = 0;
  // Derived where the load is planned, never saved: the held frame's axes
  // (part coordinates), and a roller's plane normal (zero: not planar).
  std::array<glm::dvec3, 3> frameAxes{glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                      glm::dvec3(0, 0, 1)};
  glm::dvec3 planeNormal{0.0};
  // A beam study's anchor (docs/simulation/README.md#beam-studies): points
  // in the part's frame, each coordinate value+expr (a pickup variable moves
  // the load with the pickup); one for a support, a force or a moment,
  // several for a couple. Or `joint`, two members by name: their joint.
  // `link` ties a point off the frame to its nearest path point by a rigid
  // offset (a tab) rather than refusing it.
  std::vector<std::array<ExprValue, 3>> pointsMm;
  std::array<std::string, 2> joint;
  bool link = false;
  // A beam load expanded from a mate_reaction whose mate is anchored on a
  // face: the creating feature of the body that face is on, whose member
  // the load lands on rather than the nearest path's. Never saved: the
  // expansion sets it at every run (ExpandReactionLoads).
  uint64_t onBody = 0;
  // A spread load's point (`pointsMm` are the points it is carried to),
  // each coordinate value+expr, and its force (N); its moment is
  // `momentNmm`.
  std::array<ExprValue, 3> atMm{};
  glm::dvec3 forceN{0.0};
  // A remote load's moment (N*mm) beside its force, and a spread load's.
  glm::dvec3 momentNmm{0.0};
  // A mate_reaction load's source: reaction case `reactionCase` of the
  // assembly whose tab's stable id is `assembly`, through `mate`, on its
  // side `side` ('a' or 'b'; 0: the side that places the study's part).
  // `face` (a solid study's; empty: the mate's connector face on that
  // side) is where it lands.
  struct ReactionRef {
    uint64_t assembly = 0, reactionCase = 0, mate = 0;
    char side = 0;
    bool operator==(const ReactionRef&) const = default;
  };
  ReactionRef reaction;
  bool OnJoint() const { return !joint[0].empty(); }
  // A held beam support's rotations, beside `hold`'s translations.
  std::array<bool, 3> holdRotation{false, false, false};
  // A couple's forces along `direction`, each signed by its lever (how a
  // frame is twisted through vertical wheel loads); false: each square to
  // the axis and its lever.
  bool hasDirection = false;
  // Derived where planned, never saved: a roller the symmetry cut put on
  // its plane (docs/simulation/README.md#the-symmetry-cut). Its edge is no
  // singularity, so the support-edge check leaves it out.
  bool symmetryCut = false;
};

// What a beam study holds its members to (docs/simulation/README.md
// #what-a-case-allows): the study's, and a load case's over it, each 0
// where it is not stated.
struct BeamLimits {
  // MPa a member's combined stress may reach. 0 on a case: the study's; 0
  // on the study: each member's own yield.
  ExprValue allowableMPa{0.0};
  // How many times its compression a member's Euler load must be. 0 on a
  // case: the study's; 0 on the study: 1.
  ExprValue bucklingSafety{0.0};
  bool Any() const {
    return allowableMPa.value != 0.0 || allowableMPa.Bound() ||
           bucklingSafety.value != 0.0 || bucklingSafety.Bound();
  }
};

// One load case of a study (docs/topopt/README.md#load-cases): the force and
// pressure loads that name it act together, with every support. A topology
// study minimises the weighted sum of its cases' compliances; a static study
// solves each case on one factorisation. value+expr convention.
struct LoadCase {
  std::string name;
  ExprValue weight{1.0};
  BeamLimits limits; // a beam study's
};

// A region a topology study must leave empty
// (docs/topopt/README.md#keep-outs): a body of the part, by name (another
// part's arrives as a Derived reference body), or, when `body` is empty, the
// box [boxMin, boxMax] in part coordinates (mm).
struct KeepOut {
  std::string body;
  glm::dvec3 boxMin{0.0};
  glm::dvec3 boxMax{0.0};
};

// Where a static study's mesh comes from
// (docs/topopt/README.md#a-static-study-of-the-optimised-shape): 0 = the body
// is meshed, as ever; otherwise the topology study `study`'s result, its tets
// at or above `threshold` (0 = the volume-matched level) that are connected
// to the supports, or every tet of its design domain when `whole`.
struct ShapeSource {
  uint64_t study = 0;
  double threshold = 0.0;
  bool whole = false;
};

// Whether a static run checks that its peak has settled
// (docs/simulation/README.md#a-peak-that-has-settled): Auto runs the
// refinement loop when the first solve took under the converge_auto_s
// preference and keeps refining while each step does; Always runs it
// whatever it costs; Never skips it, and the result says "not checked".
enum class ConvergeMode { Auto, Always, Never };
inline constexpr const char* kConvergeModeNames = "auto, always, never";
const char* ConvergeModeToString(ConvergeMode mode);
[[nodiscard]] bool ConvergeModeFromString(const std::string& s,
                                          ConvergeMode& out);

// What a stored result keeps (docs/simulation/README.md
// #what-a-saved-result-keeps): Surface, the boundary surface every panel and
// RPC reads; Full, the interior too, against the mesh it was solved on, so
// a reopened result can be sectioned, probed inside and exported.
enum class KeepMode { Surface, Full };
inline constexpr const char* kKeepModeNames = "surface, full";
const char* KeepModeToString(KeepMode mode);
[[nodiscard]] bool KeepModeFromString(const std::string& s, KeepMode& out);

inline constexpr int kBucklingFactorsDefault = 3;

// What a study solves for.
enum class AnalysisType {
  Static,   // linear-static: stress + displacement under loads
  Modal,    // natural frequencies + mode shapes (no external loads)
  Topology, // generative: SIMP compliance minimization -> a density field
  // Linear buckling (docs/simulation/README.md#buckling): by what factor the
  // loads can grow before the part loses stability, and in what shape.
  Buckling,
  // Steady heat conduction (docs/simulation/README.md#thermal): the
  // temperature under held, convecting, heated and heat-making loads.
  Thermal,
};

// Which program solves a study (docs/simulation/README.md#calculix). Auto
// is the in-house solver for every analysis there is today; CalculiX solves
// a static study as a second, independent answer.
enum class Solver {
  Auto,
  InHouse,
  Calculix,
};
const char* SolverToString(Solver solver);
inline constexpr const char* kSolverNames = "auto, in_house, calculix";
[[nodiscard]] bool SolverFromString(const std::string& s, Solver& out);

// A static study solved past linear (docs/simulation/README.md
// #nonlinear-static), on CalculiX: large deformation (NLGEOM, the load
// stepped up in increments, a pressure following its face), and on request
// a snap-through run that seeds the shape with the first buckling mode and
// steps the load up until the part stops carrying more. Plasticity
// (docs/simulation/README.md#plasticity): each material past its yield
// along its own hardening curve, with or without large deformation, and the
// load taken off again for the deformation it leaves. Off = linear.
struct Nonlinear {
  bool largeDeformation = false;
  bool plasticity = false;
  // The step's largest increment is its load over this many (0 = the
  // default: kNonlinearIncrements, kSnapIncrements on a snap-through run).
  int increments = 0;
  bool snapThrough = false;
  // Snap-through: the first mode's peak motion seeded into the shape (mm),
  // and the motion past which the part is taken to have failed (mm). Not
  // stated (`has*` false): derived from the part (a tenth of the wall the
  // mode bends, a tenth of the part's size). A stated 0 imperfection is the
  // perfect shape.
  double imperfectionMm = 0.0;
  bool hasImperfection = false;
  double deflectionLimitMm = 0.0;
  bool hasDeflectionLimit = false;
  bool On() const { return largeDeformation || plasticity; }
  bool operator==(const Nonlinear&) const = default;
};
inline constexpr int kNonlinearIncrements = 10;

// A static study's thermal load (docs/simulation/README.md
// #the-thermal-load-on-a-static-study): thermal expansion from a
// temperature field, against the temperature the part is stress-free at.
// FromStudy re-solves the heat of thermal study `fromStudy` on the static
// study's own mesh; Uniform takes `uniformC` everywhere; Field takes the
// expression `fieldC` of the coordinates x_mm, y_mm and z_mm (the part's
// frame) and the document's variables, at every node. `stressFreeC` is
// required for Uniform and Field; with FromStudy it may be left out
// (`hasStressFree` false) when every convection of the thermal study has one
// ambient, which it then is.
struct ThermalLoad {
  enum class Kind { None, FromStudy, Uniform, Field };
  Kind kind = Kind::None;
  uint64_t fromStudy = 0;
  double uniformC = 0.0;
  std::string fieldC;
  // The variables `fieldC` reads, by value: filled by EvaluateStudyExprs on
  // the copy a run plans, never stored.
  std::vector<std::pair<std::string, double>> fieldVariables;
  double fieldUnused = 0.0; // the number Study::VisitExprs' slot needs
  double stressFreeC = 0.0;
  bool hasStressFree = false;
  bool On() const { return kind != Kind::None; }
  bool operator==(const ThermalLoad&) const = default;
};
inline constexpr int kSnapIncrements = 20;

// A study's own material (docs/simulation/README.md
// #a-study-states-its-own-material): isotropic constants stated by the study
// in the library's units, read by every body or meshed member it solves in
// place of each body's library material. For a benchmark that prescribes
// its constants (E 1.0e7, nu 0.3 in the case's own units) rather than a
// material anyone sells. Each number but the two elastic ones may be 0 =
// not stated, exactly as a library row's: what a study needs and does not
// have is refused where the library material's would be.
struct StudyMaterial {
  double youngGPa = 0.0;        // Young's modulus, GPa (> 0)
  double poisson = 0.0;         // Poisson's ratio (0 < nu < 0.5)
  double densityKgM3 = 0.0;     // kg/m^3; 0 = none (modal, gravity refuse)
  double yieldMPa = 0.0;        // MPa; 0 = none (no factor of safety)
  double conductivityWmK = 0.0; // W/(m K); 0 = none (a thermal study refuses)
  double expansionPerK = 0.0;   // 1/K; 0 = none (a thermal load refuses)
  bool operator==(const StudyMaterial&) const = default;
};
// Its keys, in the file and on the wire, for a refusal that names them.
inline constexpr const char* kStudyMaterialKeys =
    "young_gpa, poisson, density_kg_m3?, yield_mpa?, conductivity_w_mk?, "
    "expansion_per_k?";
// The name a study's own material goes by in a message or a result.
inline constexpr const char* kStudyMaterialName = "the study's own material";
// Empty when `m` is a material a study can state; otherwise why not, naming
// the range: a modulus that is not a positive number, a Poisson's ratio
// outside (0, 0.5), and a density, yield, conductivity or expansion that is
// negative or not a number.
std::string StudyMaterialRefusal(const StudyMaterial& m);

// What a study models the part as (docs/simulation/README.md#beam-studies):
// tet10 solids meshed from its bodies, or a tube frame's members as beams.
enum class StudyModel { Solid, Beam };
inline constexpr const char* kStudyModelNames = "solid, beam";
const char* StudyModelToString(StudyModel model);
[[nodiscard]] bool StudyModelFromString(const std::string& s, StudyModel& out);

// A single-part analysis definition (linear static or modal).
struct Study {
  uint64_t id = 0;
  std::string name;
  AnalysisType type = AnalysisType::Static;
  // Absent from the file when Solid (v243). A beam study is static only.
  StudyModel model = StudyModel::Solid;
  bool IsBeam() const { return model == StudyModel::Beam; }
  // Absent from the file when Auto, so every study saved before it hashes
  // and re-saves as it did.
  Solver solver = Solver::Auto;

  // Every number of the study that can be an expression of the variables
  // (docs/variables/README.md#numbers-that-are-expressions), as the
  // document's walk reads them: evaluation (EvaluateStudyExprs), rename and
  // the refusal to delete a variable. The topology numbers only on a
  // topology study, the one whose file carries them.
  void VisitExprs(const ExprVisitor& visit);

  // Global maximum element size (mm); 0 = auto from the body bounding box.
  ExprValue meshSize{0.0};

  std::vector<Refinement> refinements;
  std::vector<Load> loads;

  // Assembly studies only (empty on a part study): who takes part, and how.
  // An occurrence not listed is ignored.
  std::vector<Participant> participants;
  const Participant* FindParticipant(uint64_t occurrenceId) const {
    for (const Participant& p : participants)
      if (p.occurrenceId == occurrenceId)
        return &p;
    return nullptr;
  }
  bool IsAssemblyStudy() const { return !participants.empty(); }

  // Static only: uniform gravity/self-weight acceleration (m/s^2 in world
  // axes; 0 = off). Needs the body's material density.
  glm::dvec3 gravity{0.0, 0.0, 0.0};

  // Modal: how many lowest natural frequencies to compute. Buckling: how
  // many factors (kBucklingFactorsDefault when not given: a symmetric
  // section has two equal first modes).
  int numModes = 6;
  // Modal only (v229): free-free, the part with no support at all. Its six
  // rigid modes are found and labelled, and `numModes` elastic modes after
  // them (docs/simulation/README.md#free-free-modes). A free study takes no
  // support: one with any is refused, never solved as supported.
  bool freeFree = false;
  // Runtime only, never saved or hashed: planned for its mesh alone
  // (mesh_study), so a study with no loads yet meshes every solid body.
  bool meshOnly = false;

  // What a stored result keeps (v229): the surface, or the whole field.
  KeepMode keep = KeepMode::Surface;

  // Topology only. The optimizer removes material from the loaded body down to
  // `volumeFraction` of its volume while keeping it as stiff as possible under
  // the study's Force/Pressure loads (gravity is intentionally ignored — a
  // design-dependent load). `filterRadius` (mm; 0 = auto) sets the minimum
  // member size. `keepFaces` are frozen solid in addition to the auto-frozen
  // support/load skin (bolt bosses, bearing seats). volumeFraction/filterRadius
  // follow the value+expr convention.
  ExprValue volumeFraction{0.3};
  ExprValue filterRadius{0.0};
  int maxIterations = 60;
  std::vector<ElementRef> keepFaces;
  std::vector<KeepOut> keepOuts;

  // Static and topology: the load cases (empty = every load is one case).
  std::vector<LoadCase> loadCases;
  // A beam study's alone: what every case allows unless it states its own.
  BeamLimits limits;
  // The index of the case named `name`, or -1.
  int FindLoadCase(const std::string& name) const {
    for (size_t i = 0; i < loadCases.size(); ++i)
      if (loadCases[i].name == name)
        return static_cast<int>(i);
    return -1;
  }

  // Static only: mesh a topology result instead of the body.
  ShapeSource shapeFrom;

  // Static only: whether a run checks its peak has settled (v206).
  ConvergeMode converge = ConvergeMode::Auto;

  // Static only: solved past linear, on CalculiX (v208).
  Nonlinear nonlinear;

  // Static only: thermal expansion under a temperature field (v212).
  ThermalLoad thermalLoad;

  // The study's own material (v227), read in place of every body's library
  // material; absent, each body's own, as every older study reads.
  std::optional<StudyMaterial> material;

  // Transient: the most recent mesh/solve error (dangling ref, no fixed
  // support, singular matrix, ...). Never serialized. Empty when healthy.
  std::string error;
};

// The library row a body of material `slug` is solved with in `study`: the
// study's own material when it states one, the body's library material
// otherwise. Every check a library material passes (stiffness, density,
// hardening, conductivity) reads this row, so a study's own material is
// refused where the library's would be, and solved where it would be.
CADMaterials::MaterialProperties StudyMaterialRow(const Study& study,
                                                  const std::string& slug);
// The row `body` is solved with: the one above for its material, its
// density then the body's mass override's when it has one
// (docs/inspect/README.md#mass-overrides) -- what a modal study and gravity
// weigh it by. A study's own material still replaces everything.
CADMaterials::MaterialProperties StudyMaterialRow(const Study& study,
                                                  const Body& body);

// Empty when a study of `type` can model the part as `model`; otherwise why
// not: a beam study is static (modal and buckling would need the element's
// consistent mass and geometric stiffness, which it does not have yet).
std::string StudyModelRefusal(StudyModel model, AnalysisType type);
// Empty when `load` belongs on a study of `model`; otherwise why not, naming
// the types the model takes and what anchors them (a point on a beam study,
// a face on a solid one).
std::string LoadModelRefusal(StudyModel model, const Load& load);

// Empty when `solver` can solve a study of `type`; otherwise why not, naming
// what can: CalculiX solves static and buckling studies (modal and topology
// are in-house), and auto and in_house solve every type there is.
std::string SolverRefusal(Solver solver, AnalysisType type);
// Whether the study has a contact (docs/simulation/README.md#contact): a
// contact support, or a participant in the contact role.
bool HasContact(const Study& study);
// Solved past linear: large deformation, or a contact.
bool IsNonlinear(const Study& study);
// The program that solves a study: its `solver`, except that a nonlinear
// study (large deformation, or a contact) set to auto solves on CalculiX
// (the in-house solver is linear).
Solver EffectiveSolver(const Study& study);
// Why `study`'s allowable stresses and buckling factors (its own and its
// cases') cannot stand, or "": only a beam study takes them, and none is
// below 0. One bound to an expression is judged once it is evaluated.
std::string BeamLimitsRefusal(const Study& study);

// Empty when a study of `type` on `solver` with `loadCases` cases can take
// `nonlinear` (and, with `contact`, a contact) with `converge`; otherwise
// why not, naming what can: a static study only, never in_house, a
// nonlinear option needs large_deformation, plasticity or a contact, a
// snap-through run needs large_deformation, one load set and no contact,
// increments are at
// least 1, a stated imperfection and deflection limit are not negative (the
// limit positive), and converge always is refused on a snap-through run and
// on a contact, whose answers refining round a stress peak does not settle,
// and on a plastic run, whose stress yield holds down.
std::string NonlinearRefusal(Solver solver, AnalysisType type,
                             const Nonlinear& nonlinear, size_t loadCases,
                             ConvergeMode converge, bool contact);
// NonlinearRefusal of `study`, then what only its contacts say: a friction
// that is negative or not a number, a contact support with a pin or on a
// study of a topology shape, on a modal or buckling study.
std::string ContactRefusal(const Study& study);
// Empty when the study's roller, held and cylindrical supports can be
// solved; otherwise why not, naming what is accepted
// (docs/simulation/README.md
// #rollers-held-directions-and-cylindrical-supports): one that holds no
// direction, a prescribed displacement that is not finite or on any study
// but a static one, a prescribed displacement on a direction not held, a
// frame on a support that is not `held`, and any of them on a topology
// study (which freezes the faces its fixed supports hold). A node one of
// them shares with a pin, or holds in a way another support contradicts,
// is refused where the mesh is (MeshPlannedStudy). Expressions must have
// been evaluated.
std::string FrameSupportRefusal(const Study& study);
// Empty when the study's thermal side can be run; otherwise why not, naming
// what is accepted (docs/simulation/README.md#thermal): a thermal load on a
// study that is not thermal, a structural load on one that is, a load's
// missing or impossible quantity (a temperature below absolute zero, a film
// coefficient that is not positive, both or neither of power_w and
// flux_w_m2), load cases, gravity, nonlinear or shape_from on a thermal
// study, and a thermal_load where it cannot go (any study but static, a
// snap-through run, beside a contact participant) or without its stress-free
// temperature where none can be derived. Checked without the document: a
// from_study that names no thermal study is the planner's.
std::string ThermalRefusal(const Study& study);
// What an ASSEMBLY study refuses of heat beyond ThermalRefusal
// (docs/simulation/README.md#a-thermal-load-on-an-assembly): a thermal
// study, a thermal load or a thermal study's load (an assembly does not
// solve heat yet), and a from_study thermal load (it would re-solve a heat
// the assembly cannot). A uniform thermal load on a static study is taken.
std::string AssemblyThermalRefusal(const Study& study);
// One thermal load's own refusal (its quantities), for add_load before it
// is added; empty when it can be applied. `type` must be thermal.
std::string ThermalLoadRefusal(const Load& load);
// Study::VisitExprs' path of a thermal load's field, whose text is read at
// each node rather than evaluated once.
inline constexpr const char* kThermalFieldPath = "thermal_load/field_c";
// Whether `name` is one of a field's coordinates: x_mm, y_mm or z_mm.
[[nodiscard]] bool IsFieldCoordinate(const std::string& name);
// Reads the variables `load`'s field names out of `symbols` into
// `fieldVariables`. False, with why, when it does not parse, names something
// that is neither a coordinate nor a variable, or a variable has a
// coordinate's name.
[[nodiscard]] bool ResolveThermalField(ThermalLoad& load,
                                       const SymbolTable& symbols,
                                       std::string* why);
// The stress-free temperature a from_study thermal load derives: the
// ambient every convection of `thermal` shares. nullopt when it has none,
// or several.
std::optional<double> DerivedStressFree(const Study& thermal);

const char* LoadTypeToString(LoadType type);
// Every load type's name, for a refusal that names what is accepted.
inline constexpr const char* kLoadTypeNames =
    "fixed, force, pressure, torque, remote, bearing, pin, contact, roller, "
    "held, "
    "cylindrical, temperature, heat_flux, convection, heat_generation, "
    "pinned, moment, couple, spread, mate_reaction, preload";
inline constexpr const char* kThermalLoadTypeNames =
    "temperature, heat_flux, convection, heat_generation";
[[nodiscard]] bool LoadTypeFromString(const std::string& s, LoadType& out);
const char* AnalysisTypeToString(AnalysisType type);
// Every analysis type's name, for a refusal that names what is accepted.
inline constexpr const char* kAnalysisTypeNames =
    "static, modal, topology, buckling, thermal";

// The CPU solver a study of this type runs, as study_status, study_results and
// the receipt name it: static and modal factor K directly (SimplicialLDLT;
// modal inverts it for the shift-invert eigen solve), topology iterates
// (conjugate gradients with an incomplete-Cholesky preconditioner).
const char* CpuSolverName(AnalysisType type);
[[nodiscard]] bool AnalysisTypeFromString(const std::string& s,
                                          AnalysisType& out);

// Evaluates every slot Study::VisitExprs visits against `symbols`, writing
// results into the value fields. On a parse/unknown-name error, sets *error
// (naming the field and the offending text) and returns false; the value
// fields keep their last good values. Lazy: called at mesh/solve time, not
// during regeneration (results are never auto-solved).
bool EvaluateStudyExprs(Study& study, const SymbolTable& symbols,
                        std::string* error);

// The load cases' rules (docs/topopt/README.md#load-cases), checked before
// any meshing: names unique and not empty, weights positive, every force and
// pressure naming a case the study has, no support naming one, every case
// carrying a load; and none on a modal study, which has no loads to group.
// A study with no cases passes when no load names one. Expressions must have
// been evaluated.
bool ValidateLoadCases(const Study& study, std::string* error);

// The face a load/refinement ref resolves to: a body (index into
// doc.GetBodies()) and a face index in that body (TopExp_Explorer order).
struct ResolvedFace {
  int bodyIndex = -1;
  int faceIndex = -1;
};

// Resolves `ref` against the document bodies exactly as ShellFeature/Measure
// do (body.createdBy == ref.featureId, then elementMap.Resolve). Returns false
// and sets *error (naming `what`) if the body or the element name is gone —
// the toponaming contract: a dangling ref is a first-class study error.
bool ResolveFace(const Document& doc, const ElementRef& ref,
                 const std::string& what, ResolvedFace& out,
                 std::string* error);

// The direction a force placed on `face` should push: INTO the part, i.e.
// the negated outward normal of that face. A force default is a direction
// with a unit attached, so it has to come from what it acts on rather than
// from a world literal (docs/ui/tool-sessions.md#defaults-and-refusals) — the
// GUI placement and add_load without an explicit `direction` both call this, so
// clicking and scripting cannot drift apart. nullopt when the ref does not
// resolve or the surface has no usable normal.
std::optional<glm::dvec3> DefaultForceDirection(const Document& doc,
                                                const ElementRef& face);

// An axis: a point on it and a unit direction (mm).
struct LoadAxis {
  glm::dvec3 origin{0.0};
  glm::dvec3 direction{0.0, 0.0, 1.0};
};
// The axis of a cylindrical face, its origin the face's centroid projected
// onto it and its direction signed so its largest component is positive (the
// surface's own sign is arbitrary). nullopt for any other face.
std::optional<LoadAxis> CylindricalFaceAxis(const TopoDS_Shape& face);
// The same for a face of a document, by ref; nullopt when the ref does not
// resolve or the face is not cylindrical.
std::optional<LoadAxis> CylindricalFaceAxis(const Document& doc,
                                            const ElementRef& face);
// The axis a torque load turns about: its own, else its face's. nullopt when
// it has none and its face is not cylindrical.
std::optional<LoadAxis> TorqueAxis(const Document& doc, const Load& load);
// Completes `load` against the face it acts on, before it is meshed: a
// torque without an axis takes the cylindrical face's, and is refused on any
// other face; a remote load without a point is refused; a pin takes its
// cylindrical face's axis and is refused on any other face. Every path that
// turns a Load into a traction calls this (part, assembly and topology
// studies), so a file and an RPC are refused the same way. Other load types
// pass unchanged.
bool CompleteLoadGeometry(const TopoDS_Shape& face, Load& load,
                          std::string* error);
// Empty when the study's `freeFree` can be solved; otherwise why not, naming
// what is accepted (docs/simulation/README.md#free-free-modes): free on any
// study but a modal one, and a free study with any load or support (it is
// the part with none: a support is never quietly dropped).
std::string FreeFreeRefusal(const Study& study);
// A bearing load's direction lies across its bore's axis: the share of its
// length along the axis may be at most this.
inline constexpr double kBearingAxialTolerance = 1e-3;
// Empty when a bearing load's `direction` can be its push: not zero, and,
// once its axis is known (CompleteLoadGeometry), across it to
// kBearingAxialTolerance. Otherwise why not, naming what is accepted.
std::string BearingDirectionRefusal(const Load& load);

// A preload load states its own preload when its magnitude is given (a
// number, or an expression); a literal 0 is the screw's own tightening.
inline bool PreloadStated(const Load& load) {
  return load.type == LoadType::Preload &&
         (load.magnitude.value != 0.0 || load.magnitude.Bound());
}
// Empty when a study can carry its preload loads; otherwise why not, naming
// what is accepted (docs/simulation/README.md#bolt-preload): a static
// linear solid study solved in-house, with no contact, no thermal load and
// no load case on a preload; a stated preload over 0; a screw named once.
// Checked without the assembly: what the screw is, and what it bears on,
// is the planner's. `onAssembly`: the study is an assembly simulation's.
std::string PreloadRefusal(const Study& study, bool onAssembly);

// A screw as a preload load models it (docs/simulation/README.md
// #bolt-preload), derived by the caller from the assembly
// (ui::PreloadedBoltOf) as the bolt check derives its joint: world mm. `why`
// non-empty: it cannot be modelled, and why.
struct PreloadedBolt {
  std::string why;
  std::string name; // its designation, ISO 4762 M8x30 - 8.8
  // The head's bearing face centre and the shank's direction from it.
  glm::dvec3 origin{0.0};
  glm::dvec3 axis{0.0, 0.0, 1.0};
  // Where the head bears, along the axis from `origin`, and the radius it
  // bears within (the head's, or the washer's outside under it); the part
  // it bears on.
  double headAtMm = 0.0;
  double headRadiusMm = 0.0;
  uint64_t headOccurrence = 0;
  // A nut: the plane its bearing face (or its washer's) presses, and its
  // radius. A tapped joint (`tapped`): the engaged thread of the last part
  // along the axis from `threadFromMm` to `threadToMm`, its bore within
  // `boreRadiusMm` of the axis.
  bool tapped = false;
  double nutAtMm = 0.0;
  double nutRadiusMm = 0.0;
  double threadFromMm = 0.0, threadToMm = 0.0;
  double boreRadiusMm = 0.0;
  uint64_t nutOccurrence = 0; // the part the nut, or the thread, bears on
  // The screw, its nut and its washers: none may take part in the study.
  std::vector<uint64_t> hardware;
  // k_b, Shigley eq. 8-17 over the grip (N/mm), and the grip (mm).
  double stiffnessNmm = 0.0;
  double gripMm = 0.0;
  // Its tightening as check_fasteners reads it: the preload and its basis
  // (nullopt: none can be derived, and the basis says why).
  std::optional<double> preloadN;
  std::string preloadBasis;
};

// One meshed body of a study.
struct StudyBodyMesh {
  int bodyIndex = -1;
  std::string bodyName;
  FemMesh mesh;
};

// Evaluates the study's expressions, resolves every ref, and meshes each body
// the study touches (any body referenced by a load or refinement), applying
// the global size and per-face refinement sizes. On any error (bad expression,
// dangling ref, mesher failure) sets study.error and *error and returns false.
// Pure meshing — no solve. Used by mesh_study (and, in FEM2, run_study).
bool MeshStudy(const Document& doc, Study& study,
               std::vector<StudyBodyMesh>& out, std::string* error);

// MeshStudy split at the thread boundary
// (docs/ui/long-operations.md#fem-meshing-and-solving): PlanStudyMesh does
// everything that needs the Document — expressions, refs, per-body settings —
// and DEEP-COPIES each shape, so MeshPlanned can run on a worker with nothing
// shared: Netgen attaches triangulation to the faces it meshes, which on the
// document's own shape would be a write under the renderer's reads. MeshStudy
// == PlanStudyMesh + MeshPlanned.
struct MeshBodyPlan {
  int bodyIndex = -1;
  std::string bodyName;
  TopoDS_Shape shape; // a copy, owned here
  MeshSettings settings;
};
struct MeshPlan {
  std::vector<MeshBodyPlan> bodies;
};
bool PlanStudyMesh(const Document& doc, Study& study, MeshPlan& out,
                   std::string* error);
bool MeshPlanned(const MeshPlan& plan, std::vector<StudyBodyMesh>& out,
                 std::string* error);

} // namespace fem
