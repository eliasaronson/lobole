// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblySolve.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json_fwd.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

// The statics of a posed assembly (docs/assemblies/README.md#mate-reactions):
// loads in, a wrench per mate out. Every top-level occurrence is a rigid
// body; the fixed ones are ground. A mate carries the wrench components its
// type does not leave free -- a ball three forces, a revolute five, a slider
// five, a cylindrical four, a planar three, a fastened mate (or a joint) six
// -- and a HELD mate carries its free ones too, which is the force or torque
// that holds it. A linear relation (a gear, a rack, a screw, ...) carries
// load between the mates it ties, by its ratio. Six equations a body, solved
// rank-revealing: a unique answer is determinate; where the mates
// over-constrain the bodies the answer is the least-norm one and the mates
// sharing it are listed. A free degree of freedom the loads do work on is
// refused, naming the mate and the generalised force on it.
//
// Pure: no document is changed. Errors are refusals (std::runtime_error),
// worded for the caller.
namespace reactions {

// ---- the request ------------------------------------------------------------

// LoadSpec, HoldSpec and Request: core/Occurrence.h, which keeps them as an
// assembly's reaction cases.

// Reads {loads?, gravity?, acceleration_g?, hold?, speed_rpm? |
// speed_mm_s?} out of `j`, refusing an unknown key inside a load or a hold,
// a malformed value and both speeds, naming what is accepted. Keys of `j`
// other than these are not looked at.
Request ParseRequest(const nlohmann::json& j);
// The request as ParseRequest reads it.
nlohmann::json RequestJson(const Request& r);

// A quantity's word, and the word read back: one of force, shear, axial,
// moment, bending, torque, hold; anything else is refused naming them.
const char* QuantityName(Quantity q);
Quantity ParseQuantity(const std::string& word);
// Whether the quantity is a moment (N*mm) rather than a force (N).
bool QuantityIsMoment(Quantity q);

// A speed stands at a motion study's sample, in the study driver's unit,
// with the driver held: refuses a speed with no study (`study` null), rpm
// on an offset study's driver and mm/s on a rotation's, and a driver the
// request does not hold.
void CheckSpeed(const Request& r, const AssemblyDocument& asmDoc,
                const MotionStudy* study);

// ---- the problem ------------------------------------------------------------

// The wrench components of a mate, in its connector axes at its joint
// point: 0..2 forces along X, Y, Z; 3..5 moments about X, Y, Z.
using Components = std::array<bool, 6>;
// What the type carries (not free) / leaves free.
Components Carried(MateType type);
Components Free(MateType type);
// The component a mate DOF moves along: Rotation -> 5, Offset -> 2.
int ComponentOf(MateDof dof);

struct Body {
  uint64_t occurrence = 0;
  std::string name;
  bool ground = false;
  glm::dmat4 world{1.0};
};

// A mate between two bodies at the pose. `pointMm` is the joint point (b's
// connector origin) and `axes` a's connector axes (columns), both world.
struct Joint {
  uint64_t mate = 0;
  std::string name;
  MateType type = MateType::Fastened;
  bool joint = false; // a weld, a bond, ...: carries six, as fastened
  uint64_t a = 0, b = 0;
  glm::dvec3 pointMm{0.0};
  glm::dmat3 axes{1.0};
  bool held = false;
};

// A linear relation: sum(coefficient * dof) = constant over its terms, each
// term a joint (an index into Problem::joints) and the DOF it moves.
struct Coupling {
  uint64_t relation = 0;
  std::string name;
  struct Term {
    size_t joint = 0;
    MateDof dof = MateDof::Rotation;
    double coefficient = 1.0;
  };
  std::vector<Term> terms;
  // A contact relation
  // (docs/assemblies/relations.md#contact-in-a-reaction-case): linear at a
  // pose, b = q(a), so a's term is the table's slope
  // where a stands (At sets it; `aTerm` is its index, -1 when a moves
  // nothing). A follower held against its cam is only pushed: `push` is
  // the sense of b's generalised force the cam can give (-toward), 0 for a
  // captive one, which either wall can push.
  std::shared_ptr<const contact::Model> contact;
  uint64_t mateA = 0;
  MateDof dofA = MateDof::Rotation;
  double aHere = 0.0; // a where the assembly stands
  int aTerm = -1;
  int push = 0;
  // A table_2d (docs/assemblies/relations.md#a-table-over-two-inputs):
  // linear at a pose too, driven = T(x, y), so x's and y's terms are the
  // table's partial derivatives where they stand (At sets them; `inTerm`
  // is each one's index, -1 when it moves nothing).
  std::shared_ptr<const Relation::Table2D> table2d;
  std::array<uint64_t, 2> inMate{};
  std::array<MateDof, 2> inDof{MateDof::Rotation, MateDof::Rotation};
  MateDof outDof = MateDof::Rotation;
  std::array<double, 2> inHere{};
  std::array<int, 2> inTerm{-1, -1};
};

// A moving body's inertia at a driver speed, at the pose, world: -m a at
// its centre of mass and -(I alpha + omega x I omega) about it.
struct Inertial {
  uint64_t occurrence = 0;
  std::string name;
  glm::dvec3 pointMm{0.0};
  glm::dvec3 forceN{0.0};
  glm::dvec3 momentNmm{0.0};
};

// A load at the pose, world.
struct Load {
  uint64_t occurrence = 0;
  std::string name;
  glm::dvec3 pointMm{0.0};
  glm::dvec3 forceN{0.0};
  glm::dvec3 momentNmm{0.0};
};

// A spring's force at the pose (docs/assemblies/README.md#springs): put on
// its two ends along the line between them, positive pushing them apart. A
// damper carries none in statics. A torsion spring's moment about its
// mate's axis (`torsion`): on b, and its opposite on a, positive turning b
// the way the mate's rotation grows; `joint` is its mate's (an index into
// Problem::joints, -1 when the mate joins two fixed occurrences).
struct SpringLoad {
  uint64_t spring = 0;
  std::string name;
  double lengthMm = 0.0;
  double forceN = 0.0;
  SpringKind kind = SpringKind::Spring;
  bool torsion = false;
  double angleRad = 0.0;
  double momentNmm = 0.0;
  int joint = -1;
};

struct Problem {
  std::vector<Body> bodies;
  std::vector<Joint> joints;
  std::vector<Coupling> couplings;
  std::vector<Load> loads;
  std::vector<SpringLoad> springs;
  // Each moving body's inertia at the request's speed (also in `loads`).
  std::vector<Inertial> inertia;
};

// ---- the answer -------------------------------------------------------------

struct JointReaction {
  // What a exerts on b, at the joint point, world.
  glm::dvec3 forceN{0.0};
  glm::dvec3 momentNmm{0.0};
  // Some of its components are shared with other mates by least norm.
  bool indeterminate = false;
  // Not solved: no load reaches the part of the assembly it is in.
  bool unloaded = false;
  // A held mate's free components, in a's connector axes (the others 0):
  // a revolute's holding torque is heldMomentNmm.z, a slider's force
  // heldForceN.z.
  glm::dvec3 heldForceN{0.0};
  glm::dvec3 heldMomentNmm{0.0};
  // What a relation passes along the mate's free DOFs, in a's connector
  // axes: a gear's torque about a revolute's Z. Not in forceN/momentNmm,
  // which are what the mate itself (and its hold) carries. The relation is
  // an ideal coupling of the DOFs: a gear mesh's separating force is not
  // modelled.
  glm::dvec3 relationForceN{0.0};
  glm::dvec3 relationMomentNmm{0.0};
  // What a torsion spring on the mate passes from a to b about its axis,
  // in a's connector axes (z): put on the bodies as a load, so not in
  // forceN/momentNmm either.
  glm::dvec3 springMomentNmm{0.0};
};

struct Solution {
  std::vector<JointReaction> joints; // parallel to Problem::joints
  // The loads on the moving bodies, and what the ground puts on them, as
  // a force and a moment about the assembly's origin: they balance.
  glm::dvec3 appliedForceN{0.0}, appliedMomentNmm{0.0};
  glm::dvec3 groundForceN{0.0}, groundMomentNmm{0.0};
  // The worst body's equilibrium left over.
  double residualN = 0.0, residualNmm = 0.0;
  bool determinate = true;
  std::vector<uint64_t> sharedAmong; // mates with an indeterminate component
};

Solution Solve(const Problem& problem);

// ---- from an assembly
// ---------------------------------------------------------

// What does not move between poses: the bodies, each mate's connector frames
// in its parts, the relations, the loads and the masses in part coordinates.
struct Prepared {
  struct PBody {
    uint64_t occurrence = 0;
    std::string name;
    bool ground = false;
    bool mirrored = false;
    double massG = 0.0;
    glm::dvec3 comLocal{0.0}; // placement coordinates
    // About the centre of mass, in the placement's axes, g mm^2.
    glm::dmat3 inertiaLocal{0.0};
    // Where the document stands: the pose of a sample that has none.
    glm::dmat4 standing{1.0};
  };
  struct PJoint {
    Joint joint; // without the pose
    glm::dmat4 localA{1.0}, localB{1.0};
    // A joint mate (a weld): the middle of its toe lines in b's placement,
    // where the joint point stands instead of b's connector origin (which
    // a joint puts at the part origin's projection onto the face, possibly
    // far from the weld). Unset: no toe found, or a mirrored side.
    std::optional<glm::dvec3> weldLocalB;
  };
  struct PLoad {
    LoadSpec spec;
    glm::dvec3 localPoint{0.0};
  };
  std::vector<PBody> bodies;
  std::vector<PJoint> joints;
  std::vector<Coupling> couplings;
  std::vector<PLoad> loads;
  // Every spring, its ends in their placements' coordinates; a torsion
  // spring's mate's connector frames there, its joint (an index into
  // `joints`, -1 for none) and the mate's rotation where it was prepared,
  // which its angle is read on the turn nearest to.
  struct PSpring {
    Spring spring; // the definition
    uint64_t occA = 0, occB = 0;
    glm::dvec3 localA{0.0}, localB{0.0};
    glm::dmat4 frameA{1.0}, frameB{1.0};
    int joint = -1;
    double nearRad = 0.0;
  };
  std::vector<PSpring> springs;
  bool gravity = false;
  glm::dvec3 accelerationG{0.0};
  // The driver's speed per second in its own unit (rad/s or mm/s); 0: none.
  double speed = 0.0;
};

// Refuses an assembly it cannot answer for (nothing fixed, a flexible
// placement, a mate in error, a relation that is not linear) and a request
// naming what is not there. `mass` is the assembly's MassProperties at the
// pose it stands in, needed when the request has gravity or an
// acceleration.
Prepared Prepare(const AssemblyDocument& asmDoc,
                 const assembly::PartResolver& parts,
                 const assembly::AssemblyResolver& asms, const Request& request,
                 const assembly::AssemblyMass* mass);

// The problem at a pose: `worldOf` places each top-level occurrence.
Problem At(const Prepared& prepared,
           const std::function<glm::dmat4(uint64_t occurrence)>& worldOf);
// ...and `mateValue` gives a mate's DOF at the pose (a contact relation's
// driver), else the value it has where the assembly stands.
Problem At(const Prepared& prepared,
           const std::function<glm::dmat4(uint64_t occurrence)>& worldOf,
           const std::function<std::optional<double>(uint64_t mate,
                                                     MateDof dof)>& mateValue);
// A motion sample's mate values, for At.
std::function<std::optional<double>(uint64_t, MateDof)>
SampleMateValues(const motion::Sample& sample);

// The problem at sample `i` of a stored run: its poses and mate values and,
// with a speed, each moving body's inertia there
// (docs/assemblies/README.md#inertia-at-a-driver-speed), its placement
// differentiated in the driver from the neighbouring samples (central
// inside the run, one-sided at its ends, across them where the run ends
// in the pose it started in). Refuses an unsolved sample and, with a
// speed, a run of fewer than three samples and a neighbour that did not
// solve or whose step was re-solved finer or jumped branch.
Problem AtSample(const Prepared& prepared, const motion::Result& run, size_t i);

// Every sample of a run solved (`problems`/`solutions` by sample).
// Refuses an unsolved sample, naming it, and a sample's own refusal
// prefixed with its index.
struct RunSolve {
  std::vector<Problem> problems;
  std::vector<Solution> solutions;
};
RunSolve SolveRun(const Prepared& prepared, const motion::Result& run);

// A mate's quantity in a solved pose. Refuses `hold` on a mate the case
// does not hold.
double QuantityOf(const Joint& j, const JointReaction& r, Quantity q);

// The sample where `mate`'s `quantity` is largest, the first of equal ones,
// and its value. Refuses a mate the statics does not solve for (gone,
// suppressed, between two fixed occurrences) and as QuantityOf does.
struct WorstAt {
  size_t sample = 0;
  double value = 0.0;
};
WorstAt PickWorst(const RunSolve& solved, uint64_t mate, Quantity q);
WorstAt WorstSample(const Prepared& prepared, const motion::Result& run,
                    uint64_t mate, Quantity q);

// A world point, force and moment carried into an occurrence's part
// coordinates -- the part as modelled, so a mirrored placement's are
// reflected back (a moment, an axial vector, changes sign under it).
struct InPart {
  glm::dvec3 pointMm{0.0}, forceN{0.0}, momentNmm{0.0};
};
InPart ToPart(const glm::dmat4& world, bool mirrored, const glm::dvec3& point,
              const glm::dvec3& force, const glm::dvec3& moment);

// ---- a reaction case --------------------------------------------------------

// The configuration a reaction case is solved under
// (docs/assemblies/README.md#a-cases-configuration): its own; else, on a
// motion study, the one the study runs under (its own, else the active
// one); else the active one. 0 is the base.
uint64_t CaseConfiguration(const AssemblyDocument& asmDoc,
                           const ReactionCase& c);
// The assembly as a request is solved under `configuration`: null when that
// is the active one (the document as it stands), else a copy with it
// active. With `solvePose` (a request where the assembly stands) the copy
// is solved, so it stands where that configuration puts it; at a motion
// sample the pose is the run's. Refused: a configuration the assembly does
// not have (naming those it has), a pose that does not solve under it.
std::unique_ptr<AssemblyDocument>
UnderConfiguration(const AssemblyDocument& asmDoc, uint64_t configuration,
                   const assembly::PartResolver& parts,
                   const assembly::AssemblyResolver& asms, bool solvePose);

// A reaction case solved (docs/assemblies/README.md#reaction-cases), in
// `asmDoc` as its configuration has it (UnderConfiguration: the caller
// passes the copy, and `mass` read on it): where
// the assembly stands, or, for a case on a motion study, at its sample of
// `run` -- that study's stored run, which the caller has found current
// (null: refused, naming the study). `mass` as Prepare takes it. Refuses
// as Prepare and Solve do, and a sample the run does not have or did not
// solve.
// A worst case (ReactionCase::worst) is solved at every sample of the run
// and stands at the one PickWorst chooses; `shared` is that run already
// solved for the case's request (null: solved here). A speed is refused
// as CheckSpeed refuses it.
struct SolvedCase {
  Prepared prepared;
  Problem problem;
  Solution solution;
  // On a motion study: the sample it stands at and the driver's value
  // there (rad or mm).
  std::optional<size_t> sample;
  double driver = 0.0;
};
SolvedCase SolveCase(const AssemblyDocument& asmDoc,
                     const assembly::PartResolver& parts,
                     const assembly::AssemblyResolver& asms,
                     const ReactionCase& c, const assembly::AssemblyMass* mass,
                     const motion::Result* run,
                     const RunSolve* shared = nullptr);
// Whether solving `c` needs the assembly's mass properties (gravity, an
// acceleration or a speed).
bool NeedsMass(const Request& r);

// What joint `k` of a solved case puts on its b side (or, `onA`, its a
// side), in that part's coordinates: the force and moment at the joint
// point, the part as modelled.
InPart OnSide(const SolvedCase& s, size_t k, bool onA);
// The joint of `mate` in a solved case, or -1.
int JointOf(const SolvedCase& s, uint64_t mate);

} // namespace reactions
