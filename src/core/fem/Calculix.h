// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// CalculiX (`ccx`) as a study solver (docs/simulation/README.md#calculix).
//
// A solver behind the study API, not a second API: the study is planned,
// meshed and loaded by our own pipeline, and the deck carries what that
// pipeline made -- the Netgen tet10 mesh, a material per domain, the
// assembled nodal forces, the supports as boundaries and transforms. ccx
// solves it in a directory of its own; we read the displacement back, hold
// it to the residual rule against our own K, and compute everything else
// (stresses, reactions, the support-edge flag) with the code an in-house
// answer goes through. A study that needs ccx where there is none is
// refused, saying how to install it; a ccx failure is refused with ccx's
// own words. Nothing falls back to the in-house solver.
//
// ccx is GPL-2.0-or-later and runs as a separate process that talks to us
// only through files: aggregation, not a combined work.

#include "core/fem/FemSolveOptions.h"
#include "core/fem/FemSolver.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace fem {

namespace shell {
struct Model;
struct Hold;
struct Case;
struct Given;
} // namespace shell

namespace beam {
struct FrameModel;
struct Support;
struct CaseLoads;
struct Solution;
} // namespace beam

// The oldest ccx the suites run (Ubuntu 24.04's 2.21); anything older is
// refused rather than trusted.
inline constexpr int kCalculixOldestMinor = 21;

struct CalculixInstall {
  std::string path; // the executable
  int major = 0;
  int minor = 0;
  std::string Version() const; // "2.23"
  std::string Name() const;    // "calculix 2.23", as a result names it
};

// The sentence a run without ccx is refused with: every way to get one.
std::string CalculixInstallSentence();

// Finds ccx, in this order: `settingPath` (the calculix_path setting),
// LOBOLE_CCX, a `ccx` beside the executable (<prefix>/lib/lobole/ccx, or
// ccx.exe beside lobole.exe), then PATH. A path the setting or LOBOLE_CCX
// names is the one asked for: when it is not a ccx this build can run it is
// refused by name, never passed over for the next. nullopt with `why` (which
// ends with CalculixInstallSentence) when there is none.
std::optional<CalculixInstall> FindCalculix(const std::string& settingPath,
                                            std::string* why);
// Runs `ccx -v` on `path` -- once per path, size and modification time --
// and reads "This is Version 2.NN"; refuses one older than 2.21.
std::optional<CalculixInstall> ProbeCalculix(const std::string& path,
                                             std::string* why);

// What a run needs beyond the study, made where the app is (the job's
// thread) and read on the worker.
struct CalculixRun {
  CalculixInstall ccx;
  // The run directories' parent: $XDG_CACHE_HOME/lobole/calculix.
  std::string runRoot;
  int threads = 1; // OMP_NUM_THREADS and CCX_NPROC_*
  // Past it the process is killed and the run refused (0 = none).
  double timeoutSeconds = 0.0;
  // What the instance has free (0 = AvailableMemoryBytes() now). A test
  // sets it.
  uint64_t availableBytes = 0;
  // Told each run's memory estimate (bytes) before ccx starts.
  std::function<void(uint64_t)> estimated;
  // A nonlinear run's progress: the load it has reached over the load it
  // runs to, as each increment lands in the .sta.
  std::function<void(double)> progress;
};

// The memory a linear static ccx run of `dofs` degrees of freedom is
// estimated to take, in bytes (SPOOLES factorises in core and has no
// out-of-core mode). Calibrated from measured runs: the comment at its
// definition says which.
uint64_t CalculixStaticMemoryEstimate(size_t dofs);
// The same for a nonlinear (NLGEOM) run, which also holds the tangent
// stiffness it rebuilds each iteration.
uint64_t CalculixNonlinearMemoryEstimate(size_t dofs);
// The same for a steady heat run of `nodes` nodes (one degree of freedom
// each), which ccx solves as Newton iterations on the same solver.
uint64_t CalculixHeatMemoryEstimate(size_t nodes);
// The memory this instance has, in bytes: the lower of the machine's
// MemAvailable and, for every cgroup the process is in up to the root, its
// memory.max (or memory.high) less what it uses (memory.current, less its
// inactive file cache). On macOS, the free, inactive and speculative pages.
// 0 when the platform does not say.
uint64_t AvailableMemoryBytes();
// The same, read from a /proc and a /sys/fs/cgroup at the given roots (a
// test's fake tree; /proc/self/cgroup is read from `procRoot`/self/cgroup).
uint64_t AvailableMemoryBytesUnder(const std::string& procRoot,
                                   const std::string& cgroupRoot);
// The most this instance may ever use: the machine's memory, or the lowest
// memory.max (or memory.high) of a cgroup it is in. 0 when the platform does
// not say.
uint64_t MemoryCeilingBytes();
uint64_t MemoryCeilingBytesUnder(const std::string& procRoot,
                                 const std::string& cgroupRoot);

// The forces SolveCases applies for one case, at every node in x, y, z
// (N): the gravity body force (`gravityAccel` mm/s^2) and the face
// tractions, integrated the same way.
bool NodalForces(const FemMesh& mesh, const std::vector<Material>& byDomain,
                 const std::vector<FaceLoad>& loads,
                 const glm::dvec3& gravityAccel, std::vector<glm::dvec3>& out,
                 std::string* error);

// The deck for one case: nodes, C3D10 elements in one ELSET per mesh domain,
// a material and section per domain, fixed nodes as *BOUNDARY, nodes held in
// a pin's frame as a cylindrical *TRANSFORM about the pin's axis with their
// held directions as *BOUNDARY in it, a tie as one *EQUATION in those
// frames, and `nodalForces` as *CLOAD (in a transformed node's frame). One
// *STATIC step printing U to the .dat (to the precision ReadDatDisplacements
// reads) and the .frd -- or, with `buckleFactors` > 0, a *BUCKLE step for
// that many factors, the forces its reference load. A held node's frame is the
// pin's of `pins` whose facets have it. Refused, before anything is written,
// for what it cannot express (a node of two pins' faces held in a frame).
//
// With `nonlinear`, the steps are *STATIC under NLGEOM instead, each running
// the load up to its factor: `nodalForces` (the dead loads) scaled by it,
// each pressure of `nonlinear->loads` a follower *DLOAD on its tets' faces,
// and each torque or remote load a reference node carrying the force and
// moment its in-house traction sums to, spread over its face by
// *COUPLING/*DISTRIBUTING. ccx's residual criterion is tightened to
// kNonlinearResidual, and each increment prints U and the supports' RF.
//
// Without `nlgeom` (a contact solved at small deformation) the steps are
// plain *STATIC, and every load is in `nodalForces`. Each of `contacts` is
// a face-to-face penalty *CONTACT PAIR (docs/simulation/README.md#contact):
// the body's facets as the slave surface against the partner's, a rigid
// partner of `partners` written after the mesh with every node fixed; each
// pair prints its contact statistics and pressures every increment. The
// nodes of `stabilized` take weak grounded springs.
struct NonlinearStep {
  double toFactor = 1.0;
  double maxIncrement = 0.1; // in load factor
};
struct DeckNonlinear {
  std::vector<FaceLoad> loads; // the pressures, torques and remote loads
  std::vector<NonlinearStep> steps;
  double minIncrement = 1e-5;
  int maxIncrements = 1000;
  bool nlgeom = true;
  const std::vector<StudyJobBody::ContactPair>* contacts = nullptr;
  const std::vector<FemMesh>* partners = nullptr;
  const std::vector<StudyJobBody::Stabilized>* stabilized = nullptr;
  // Per group of `stabilized`, the stiffer springs (N/mm per node) that hold
  // it through the first step -- the settling step, the first increment of
  // the load -- while its contact closes, removed (*MODEL CHANGE) for the
  // rest. Empty: none, and no settling step.
  std::vector<double> settlePerNode;
  // Plasticity (docs/simulation/README.md#plasticity): each material's
  // hardening curve as *PLASTIC, the stress and equivalent plastic strain
  // printed at every integration point of the body (*EL PRINT S, PEEQ) each
  // increment; and with `unload`, a last step that takes every load off.
  bool plasticity = false;
  bool unload = false;
};
// The weak springs of `jb.stabilized`, their stiffness derived from the
// part's own: the mesh clamped where its contacts can close (every pair's
// facets in it, and its own supports) under the case's `loads` and
// gravity, its stiffness k = F^2 / (f . u) (N/mm, F the sum of the nodal
// loads' magnitudes), and each group's springs together kStabilization k.
// A case whose only load is thermal is measured under a uniform body force
// along (1, 1, 1) instead (a load's scale cancels in k). Springs scaled
// from the modulus and the part's size instead were stiffer than a thin
// spring part and held it in place of its contact (a 0.5 mm clip: 62 % of
// its grip). Fails, saying why, when that solve fails.
bool WeakSprings(const StudyJobBody& jb, const std::vector<Material>& mats,
                 const std::vector<FaceLoad>& loads,
                 const glm::dvec3& gravityAccel, const SolveOptions& options,
                 std::vector<StudyJobBody::Stabilized>& out,
                 std::string* error);
// The settling step's springs (DeckNonlinear::settlePerNode): a part held
// only by a contact that touches at a point closes nothing in the first
// iteration, and under the weak springs alone its first increment of load
// would throw it right through its partner. Through the first increment
// (`firstFactor` of `loads` and gravity) each group's springs, summed over
// its nodes, move it kSettleMotion of the mean edge of its contact's
// facets under the whole of that increment's load; they are removed once
// the contact holds it.
inline constexpr double kSettleMotion = 0.1;
std::vector<double> SettleSprings(const StudyJobBody& jb,
                                  const std::vector<Material>& mats,
                                  const std::vector<FaceLoad>& loads,
                                  const glm::dvec3& gravityAccel,
                                  double firstFactor);

// Contact (docs/simulation/README.md#contact). The penalty -- the contact
// pressure per overclosure, MPa/mm -- is kContactPenalty times the softer
// side's Young's modulus over the mean edge of the body's contact facets:
// an overclosure of 1/kContactPenalty of what that pressure strains one
// element by. ccx's own default for node-to-face contact is 50 times the
// first material's modulus whatever the element size (unit-bound: it reads
// as per mm); face-to-face has none, and its manual's range is 5 to 50.
// Measured on a steel ball on a rigid flat at a/6 (the [contact] Hertz
// case): 5 reads the contact radius +0.9 % and the peak pressure +1.7 %,
// 15 -1.6 % and +3.4 %, 50 -3.3 % and +4.0 % -- the stiffer, the more the
// pressure gathers on the points that close first -- so the soft end. The
// stick slope is the penalty over
// kStickSlopeRatio, as ccx's manual advises ("about 100 times smaller than
// the spring constant"). A part held only by a contact takes weak springs
// whose stiffness, summed over its nodes, is kStabilization times its OWN
// stiffness under its load (WeakSprings): a hundredth of the
// kNonlinearBalance share they may carry before the answer is refused.
inline constexpr double kContactPenalty = 5.0;
inline constexpr double kStickSlopeRatio = 100.0;
inline constexpr double kStabilization = 1e-5;
// The pressure per overclosure of a pair (MPa/mm): `youngMPa` the softer
// side's modulus, `edgeMm` the mean edge of the body's contact facets.
double ContactPenalty(double youngMPa, double edgeMm);
// ccx's equilibrium criterion on a nonlinear run (*CONTROLS R_n and R_p:
// the largest residual force over the mean nodal force; its default is
// 0.005). Measured on a shallow arch to its snap, 1e-6 took 98 iterations
// where the default took 103: Newton's last iteration is quadratic.
inline constexpr double kNonlinearResidual = 1e-6;
//
// Under a thermal load (`thermal`, docs/simulation/README.md
// #the-thermal-load-on-a-static-study) each material carries *EXPANSION,
// ZERO=T0, the nodes start at T0 (*INITIAL CONDITIONS, TYPE=TEMPERATURE),
// and each step sets every node's temperature (*TEMPERATURE), which a
// nonlinear step ramps with its load; a plastic run's unloading step returns
// them to T0. `nodalForces` are then the mechanical loads alone: ccx makes
// the thermal one.
bool WriteDeck(std::ostream& out, const FemMesh& mesh,
               const std::vector<Material>& byDomain, const Supports& supports,
               const std::vector<StudyJobBody::PinSupport>& pins,
               const std::vector<glm::dvec3>& nodalForces,
               const std::string& title, std::string* error,
               int buckleFactors = 0, const DeckNonlinear* nonlinear = nullptr,
               const NodalTemperature* thermal = nullptr);

// A steady heat deck (docs/simulation/README.md#thermal): the nodes, the
// C3D10 elements per domain each with its *CONDUCTIVITY, the held nodes as
// *BOUNDARY on degree of freedom 11, the flux faces' and sources' nodal heat
// (HeatNodalLoads) as *CFLUX, each convecting facet a *FILM on its tet's face
// (F1-F4), and one *HEAT TRANSFER, STEADY STATE step printing NT. Units mm,
// mW, degrees C.
bool WriteHeatDeck(std::ostream& out, const FemMesh& mesh,
                   const std::vector<Material>& byDomain,
                   const HeatLoads& loads, const std::string& title,
                   std::string* error);
// Every node's temperature from the first NT block of a ccx .dat.
bool ReadDatTemperatures(const std::string& path, size_t nNodes,
                         std::vector<double>& out, std::string* error);
// The heat of one mesh solved on CalculiX: the deck written, ccx run in a
// run directory of its own as SolveBodyOnCalculix runs one, NT read back
// into `temperature` (every node). The caller holds it to K_T (SolveHeat
// with the answer given). Refused past the memory free as a static run is.
bool HeatOnCalculix(const FemMesh& mesh, const std::vector<Material>& mats,
                    const HeatLoads& loads, const std::string& bodyName,
                    const SolveOptions& options,
                    std::vector<double>& temperature, std::string* error);

// The relative precision of a displacement ReadDatDisplacements reads: ccx
// prints U as E13.6, seven significant digits.
inline constexpr double kCalculixDatPrecision = 5e-7;
// Every node's displacement from the first U block of a ccx .dat (*NODE
// PRINT), nodes numbered 1..nNodes. False with `error` when the file lacks
// one or a node.
bool ReadDatDisplacements(const std::string& path, size_t nNodes,
                          std::vector<glm::dvec3>& out, std::string* error);
// A *BUCKLE run's .dat: its factors (in the order ccx printed them) and
// each mode's shape (every node, numbered 1..nNodes). False with `error`
// when the file lacks the table or a node of a mode.
bool ReadDatBuckling(const std::string& path, size_t nNodes,
                     std::vector<double>& factors,
                     std::vector<std::vector<glm::dvec3>>& shapes,
                     std::string* error);
// The first line of `text` that carries "*ERROR", trimmed; empty when none.
std::string FirstCalculixError(const std::string& text);
// Removes the run directories under `root` whose process (<pid>-<n>) is no
// longer running: a failed run's directory is kept for its owner to read,
// and swept once that owner has gone.
void SweepDeadRunDirs(const std::string& root);

// What holds `jb` before any contact is found: its fixed nodes and its
// roller, held and cylindrical supports' nodes. Defined in FemStudy.cpp.
Supports BaseSupports(const StudyJobBody& jb);

// The supports a static solve of `jb` holds, one per case of `rhs`: its
// fixed nodes and held nodes (BaseSupports), and with pins the contact set the
// in-house iteration (SolveWithPins) settles on, held as it is in that
// iteration's last solve. `pinRows` gets each case's pin reaction rows (contact
// area), which a result solved under those supports reports. Defined in
// FemStudy.cpp.
bool StaticSupportsOf(
    const StudyJobBody& jb, const std::vector<Material>& mats,
    const std::vector<std::vector<FaceLoad>>& rhs,
    const glm::dvec3& gravityAccel, const SolveOptions& options,
    std::vector<Supports>& supports,
    std::vector<std::vector<FemResults::SupportReaction>>& pinRows,
    std::string* error);

// One body of a static study solved on CalculiX, case by case: the deck
// written from `jb`, ccx run in <runRoot>/<pid>-<n> under `options.calculix`
// (cancelled by `options.cancelled`, killed past the timeout), U read back
// and handed to SolveCases as a given answer. One result per case, with the
// in-house rows a pin's contact gives. The run directory is removed on
// success and kept, and named, on failure.
bool SolveBodyOnCalculix(const StudyJobBody& jb,
                         const std::vector<Material>& mats,
                         const std::vector<std::vector<FaceLoad>>& rhs,
                         const glm::dvec3& gravityAccel,
                         const SolveOptions& options,
                         std::vector<FemResults>& out, SolveReport& report,
                         std::string* error,
                         std::vector<Supports>* supportsOut = nullptr);

// A buckling study's modes solved on CalculiX (docs/simulation/README.md
// #buckling): the deck WriteDeck writes under `supports` (the base state's,
// a pin's contact set held), with a *BUCKLE step for `numFactors` factors
// in place of *STATIC. The factors are read from the .dat and the mode
// shapes from the .frd; `modes` ascend by |factor| as SolveBuckling's do.
bool BucklingOnCalculix(
    const StudyJobBody& jb, const std::vector<Material>& mats,
    const Supports& supports, const std::vector<FaceLoad>& loads,
    const glm::dvec3& gravityAccel, int numFactors, const SolveOptions& options,
    std::vector<FemResults::ModeShape>& modes, std::string* error);

// A nonlinear static run (docs/simulation/README.md#nonlinear-static) of one
// body, on CalculiX: the load is stepped up under NLGEOM to `maxFactor`
// (1 for a large-deformation run; a snap-through run's cap), its largest
// increment maxFactor / increments. Each increment's U and the supports' RF
// are read from the .dat as ccx writes them.
//
// A snap-through run stops at the first of: the solve no longer converging
// where the part's stiffness has run out (a limit point), a converged
// increment that jumps to another branch (a snap: its compliance
// kSnapJumpRatio times the increment before's), or the motion passing
// `deflectionLimitMm`. A snap or the deflection limit is bracketed again by
// a second run over that one increment, at a tenth of it. A
// large-deformation run goes to its load; one that stops converging on the
// way is refused with the factor it reached, and a snap on the way is
// reported, not hidden.
//
// The answer is checked for equilibrium at the factor it reports: the
// supports' total reaction against the load applied there (a pressure on
// the deformed faces), within kNonlinearBalance of the load carried.
inline constexpr double kSnapJumpRatio = 4.0;
inline constexpr double kNonlinearBalance = 1e-3;
struct NonlinearRequest {
  bool nlgeom = true; // large deformation; false: a contact run's small one
  bool snapThrough = false;
  // Each material past yield along its hardening curve
  // (docs/simulation/README.md#plasticity): the fields are read from the
  // stress and plastic strain ccx prints; a run that stops converging as
  // its stiffness runs out has collapsed there, which is its answer; and
  // one that reaches its load (not a snap-through run) takes it off again
  // for the deformation left behind.
  bool plasticity = false;
  double maxFactor = 1.0;
  int increments = 10;
  double deflectionLimitMm = 0.0; // a snap-through run's
  // Each node's yield strength (MPa; 0 none), for the factor the path first
  // yields at. Empty: not looked for.
  std::vector<double> yieldAt;
};
// `jb.mesh` is the shape solved (a snap-through run's seeded one), under
// `supports`; `loads` every face load of the case. `out` gets the fields at
// the factor reported and each support node's reaction (nodeReaction);
// `summary` how the run went, and `contacts` each of `jb.contacts` there.
//
// A contact's partner carries its share of the equilibrium check (a rigid
// partner's reaction, the springs' force); springs that carry more than
// kNonlinearBalance of the load are holding a part nothing else holds, and
// the answer is refused, naming it.
bool NonlinearOnCalculix(
    const StudyJobBody& jb, const std::vector<Material>& mats,
    const Supports& supports, const std::vector<FaceLoad>& loads,
    const glm::dvec3& gravityAccel, const NonlinearRequest& request,
    const SolveOptions& options, FemResults& out,
    StudyBodyResult::Nonlinear& summary, std::string* error,
    std::vector<StudyBodyResult::ContactResult>* contacts = nullptr);

// The deck the study would run for body `body` and case `caseIndex` of a
// meshed study (export_study_inp): what SolveBodyOnCalculix writes, with no
// ccx needed.
bool WriteStudyDeck(const StudyJobInput& in, size_t body, size_t caseIndex,
                    std::ostream& out, const std::string& title,
                    std::string* error);

// A beam study on CalculiX (docs/simulation/README.md
// #a-beam-study-on-calculix). The deck for one case: each element of the
// model as B32R elements of the CalculiX manual (a mid-node at each one's
// chord middle, an element cut so none is longer than kCalculixBeamLengthOds
// outer diameters) with *BEAM SECTION, SECTION=PIPE (outer radius, wall)
// oriented in ElementAxes, a rigid link as a B32R of kCalculixLinkStiffness
// times the stiffest member's modulus on a solid section, the supports as
// *BOUNDARY on the six degrees of freedom of their nodes, the point loads as
// *CLOAD and gravity as *DLOAD GRAV on every member with its *DENSITY. One
// *STATIC step printing U at the model's nodes to the .dat and each
// element's section forces (*EL FILE, SECTION FORCES) to the .frd.
//
// An element longer than three times kCalculixBeamEndOds OD is cut with a
// B32R of that length at each end and its section forces read in the
// middle, clear of the knots ccx makes at its joints: read in the B32R next
// to a joint they miss its balance by up to a third of the load (a portal
// frame's corners). Shorter B32Rs than that are softer in tension the
// shorter they are (0.8 % at 4 OD, 1.9 % at 2 OD, 5.8 % at 1 OD on a tube
// pulled: the expanded pipe's bricks), so the end ones stop at 2 OD.
inline constexpr double kCalculixBeamLengthOds = 4.0;
inline constexpr double kCalculixBeamEndOds = 1.0;
inline constexpr double kCalculixLinkStiffness = 1000.0;
bool WriteBeamDeck(std::ostream& out, const beam::FrameModel& model,
                   const std::vector<beam::Support>& supports,
                   const beam::CaseLoads& loads, const std::string& title,
                   std::string* error);
// Every case of a beam study solved on CalculiX, one run each, the run
// directory made and swept as a static run's: the translations read from
// the .dat, each element end's section forces from the section forces ccx
// printed at the middle node of the B32R in the middle of the element
// (carried to the end by the element's own equilibrium under its gravity
// load: next to a joint ccx's are not statics), and the two made a
// Solution by beam::CompleteGiven.
bool BeamOnCalculix(const beam::FrameModel& model,
                    const std::vector<beam::Support>& supports,
                    const std::vector<beam::CaseLoads>& cases,
                    const SolveOptions& options, beam::Solution& out,
                    std::string* error);

// A shell study on CalculiX (docs/simulation/README.md
// #a-shell-study-on-calculix). The deck for one case: the model's nodes
// (node k is k + 1), each element an S6 -- its three corners and a node at
// the middle of each edge, shared with the neighbour -- in one ELSET per
// section with its *SHELL SECTION (the nodes are the mid-surface already:
// no OFFSET), turned so its normal is the model's top; the holds as
// *BOUNDARY, a midside node holding what both its corners hold; and the
// case's loads as *CLOAD, worked out here as the S6 takes them (a pressure
// and gravity a third of the element's to each midside node, an edge load
// a sixth to each corner and two thirds to its middle) so the reaction is
// what ccx prints less the load at the node. One *STATIC step printing U
// at the corners and RF at the held nodes. S6 rather than S3: ccx expands
// a shell into a layer of solid elements, and S3's wedges lock in bending
// (a simply supported plate 16 across read 11 % of Timoshenko's
// deflection; S6 0.15 % under it). Refused, before anything is written:
// a sandwich's core, a tie, solid elements, a moment at a node, a model
// over its node count limits. A laminate is *SHELL SECTION, COMPOSITE,
// each ply its own orthotropic material and orientation.
bool WriteShellDeck(std::ostream& out, const shell::Model& model,
                    const std::vector<shell::Hold>& holds,
                    const shell::Case& loads, const std::string& title,
                    std::string* error);
// Why `model` does not solve on CalculiX, empty when it does: a sandwich's
// core, a tie, solid elements.
std::string ShellCalculixRefusal(const shell::Model& model);
// Every case of a shell model solved on CalculiX, one run each in a run
// directory of its own as a static run's: the corners' translations read
// from the .dat, and each held node's reaction (RF less the load the deck
// put there; a held midside node's split between its corners) -- what
// shell::SolveStatic completes with the rotations (shell::Options::given).
bool ShellOnCalculix(const shell::Model& model,
                     const std::vector<shell::Hold>& holds,
                     const std::vector<shell::Case>& cases,
                     const SolveOptions& options,
                     std::vector<shell::Given>& out, std::string* error);

// A shell model's lowest `numModes` modes on CalculiX (S6, *FREQUENCY):
// each one's frequency, effective mass along the world axes, and the
// corners' translations, which shell::SolveStatic completes with the
// rotations (shell::Options::given). Refused as the static run is, and
// when a section has no mass.
struct ShellCalculixMode {
  double frequencyHz = 0.0;
  glm::dvec3 effectiveMassKg{0.0};
  std::vector<glm::dvec3> translation;
};
bool ShellModesOnCalculix(const shell::Model& model,
                          const std::vector<shell::Hold>& holds, int numModes,
                          const SolveOptions& options,
                          std::vector<ShellCalculixMode>& out,
                          std::string* error);

} // namespace fem
