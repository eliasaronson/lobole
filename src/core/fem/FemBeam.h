// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Beam elements for tube frames (docs/simulation/README.md#beam-studies).
//
// A frame built with the tube system is a space frame of welded beams, and
// this is the model of it: every member a chain of two-node Timoshenko beams
// along its DESIGN path (line-arc-line, unclipped), joined where the joint
// graph says (tube::FindJoints: the Copes, else the nearest path within one
// OD), an eccentric joint tied by an exact rigid link rather than a stiff
// beam. It is its own structure beside FemMesh, which is tet10 only and has
// no rotation degree of freedom.
//
// Units: mm, N, MPa (N/mm^2), N*mm. Every node carries six DOF: the three
// translations, then the three rotations (radians), world axes.

#include "core/tube/Frame.h"

#include <glm/glm.hpp>

#include <array>
#include <optional>
#include <string>
#include <vector>

class Document;

namespace fem::beam {

// The program a beam study names as its solver.
inline constexpr const char* kBeamSolverName = "cpu (beam, SimplicialLDLT)";

// A thin- or thick-walled circular tube's section, from its OD and wall
// (a wall of 0 or of half the OD is a solid bar). The shear coefficient is
// Cowper's for a hollow circle (J. Appl. Mech. 1966), which tends to
// 2(1+nu)/(4+3nu) for a thin wall.
struct Section {
  double od = 0.0, wall = 0.0;
  double area = 0.0;    // mm^2
  double inertia = 0.0; // mm^4, about any diameter
  double polar = 0.0;   // mm^4, J = 2I
  double shearFactor = 0.0;
  static Section Tube(double od, double wall, double poisson);
};

struct Material {
  double youngMPa = 0.0;
  double poisson = 0.0;
  double densityKgM3 = 0.0; // 0: no density (gravity refuses)
  double yieldMPa = 0.0;    // 0: no factor of safety
  std::string name;
  double ShearMPa() const { return youngMPa / (2.0 * (1.0 + poisson)); }
};

// One member as the model reads it: the frame member (its design path,
// OD and the Copes that name its neighbours) and what the model adds.
struct MemberInput {
  tube::FrameMember frame; // name = the member's (its Pipe's) name
  // The body it is, as results name it: one name a member, so the second
  // length of a body that is two copies fused at an angle is "<body> #2".
  std::string body;
  std::string solid; // the Body's own name
  // The body's creating feature: what a face on it names it by
  // (ElementRef::featureId), so a load read off a mate on that face lands
  // on this member.
  uint64_t createdBy = 0;
  double wall = 0.0;
  Material material;
  // What sizing it needs (docs/simulation/README.md#sizing-the-members):
  // the Pipe that made it, its OD's and wall's expressions ("" for a
  // number), and the library material its body is of, which is what its
  // stock is sold in whatever the study solves it as.
  uint64_t pipe = 0;
  std::string pipeName;
  std::string odExpr, wallExpr;
  std::string stock;
};

// A point the study anchors a support or a load at, resolved onto the
// model: the nearest point of the nearest member's path becomes a node. A
// point farther than one OD from every path is refused unless `link`, which
// ties a node AT the point to that nearest point by a rigid offset (a tab,
// exact). `joint` names two members instead of a point: their joint's node.
struct Anchor {
  glm::dvec3 point{0.0};
  bool link = false;
  // Non-zero: the point lands on the member (or nearest of the members)
  // of the body this feature created, not the nearest of all -- a tab
  // welded to one tube near a node where another's path passes closer.
  uint64_t onBody = 0;
  std::array<std::string, 2> joint; // both empty: a point anchor
  bool IsJoint() const { return !joint[0].empty(); }
};

struct Node {
  glm::dvec3 p{0.0};
  int member = -1; // the member it lies on (-1: a linked anchor's own node)
  double s = 0.0;  // its arc length along that member's path
};

struct Element {
  int a = 0, b = 0; // node indices
  int member = 0;
  double sa = 0.0, sb = 0.0; // arc length along the member at a and b
};

// A rigid link: `slave`'s six DOF follow `master`'s through the offset
// between them, u_s = u_m + theta_m x (x_s - x_m), theta_s = theta_m.
struct Link {
  int master = 0, slave = 0;
};

struct ModelJoint {
  tube::FrameJoint joint;
  int nodeA = -1, nodeB = -1; // equal when the paths meet (merged)
  bool linked = false;        // the paths miss: a rigid link ties them
};

struct ModelMember {
  std::string name, body, solid; // as MemberInput's
  Section section;
  Material material;
  std::vector<glm::dvec3> path;
  double pathLength = 0.0;
  std::array<double, 2> span{0.0, 0.0}; // the modelled stretch
  std::vector<int> elements;            // in order along it
  // The longest stretch of it between two joints (or a joint and its end),
  // mm: what Euler's load is taken over, pinned at both ends.
  double bucklingLengthMm = 0.0;
  // Bent within its modelled stretch: Euler's load describes a straight
  // member, so a bent one has none.
  bool bent = false;
};

// The Euler load of a straight member, N: pi^2 E I / L^2 over its
// bucklingLengthMm, pinned ends. Nullopt for a bent one.
std::optional<double> EulerLoadN(const ModelMember& m);

struct FrameModel {
  std::vector<ModelMember> members;
  std::vector<Node> nodes;
  std::vector<Element> elements;
  std::vector<Link> links;
  std::vector<ModelJoint> joints;
  // Ends that meet nothing (member_end_unattached), and bodies of the part
  // that are not members, by name with why (a tab, a gusset, a plate:
  // leaving one out is a lower bound on stiffness).
  std::vector<tube::FrameJoints::Loose> unattached;
  std::vector<std::pair<std::string, std::string>> notModelled;
  // Per anchor given to the build, its node (-1: refused, see `error`), and
  // how far the point was from the path it resolved onto.
  std::vector<int> anchorNodes;
  std::vector<double> anchorOffsets;
  int FindMember(const std::string& name) const; // by member or body name
  // The modelled mass, kg: each element's section times its length (node to
  // node, the model's, not the cut list's).
  double MassKg() const;
};

// Builds the model of `members`, with a node for every anchor. False with
// the reason (an anchor too far from every path and not linked, a joint
// that names members which do not meet) in `error`.
bool BuildFrameModel(const std::vector<MemberInput>& members,
                     const std::vector<Anchor>& anchors, FrameModel& out,
                     std::string* error);

// The members of part `doc` (every body whose provenance is a Pipe on a
// bent path, with that Pipe's OD and wall and its Copes), each along the
// path its metal is on (tube::MemberBodies: a mirror's or a pattern's copy
// where the copy is); every other body goes to `notModelled`.
struct PartMembers {
  std::vector<MemberInput> members;
  std::vector<std::pair<std::string, std::string>> notModelled;
  // Why the frame cannot be modelled, naming the body and the feature: a
  // tube whose place no path gives. Whoever builds a model of these members
  // refuses with it. "" when every tube has its place.
  std::string refused;
};
PartMembers MembersOfPart(const Document& doc);

// --- the solve -----------------------------------------------------------

// A support at a node: which of its six DOF are held (x, y, z, rx, ry, rz).
struct Support {
  int node = 0;
  std::array<bool, 6> hold{};
  uint64_t id = 0; // the study's load id, for the reaction
};

// One load case: forces and moments at nodes, and gravity (m/s^2, world
// axes) applied to every member's section as a consistent line load.
struct CaseLoads {
  std::string name;
  std::vector<std::pair<int, std::array<double, 6>>> nodal;
  glm::dvec3 gravity{0.0};
};

// The largest von Mises over the section's outer surface, from the internal
// section forces in the element's axes {N, Vy, Vz, T, My, Mz}: at each point
// round the tube the axial and bending stress there with the torsion and
// the transverse shear's thin-wall flow there (2V/A at the neutral axis,
// zero at the extreme fibre). `atDeg`, where round it (from local y).
double SectionVonMises(const Section& s, const std::array<double, 6>& forces,
                       double* atDeg = nullptr);

// Per element end, the section forces in the element's local axes: N
// (along it), the two shears, the torque and the two bending moments. And
// the stresses read off them (docs/simulation/README.md#beam-stresses).
struct EndForces {
  double axial = 0.0, shear = 0.0, torque = 0.0, moment = 0.0; // magnitudes
  double axialSigned = 0.0;                                    // + tension
  double axialStress = 0.0, bendingStress = 0.0, torsionStress = 0.0,
         shearStress = 0.0, combined = 0.0;
  // The extreme fibre's von Mises, sqrt((N/A + M c/I)^2 + 3 (T c/J)^2):
  // where a thin tube's bending peaks its shear from V is zero, so this is
  // the fibre's own (the measure an Euler-Bernoulli frame model reports).
  // `combined` is the largest over the whole section (SectionVonMises),
  // which is the fibre's or more where the shear is large.
  double fibre = 0.0;
  // The section forces they were read off {N, Vy, Vz, T, My, Mz}, signed.
  std::array<double, 6> section{};
};

// The stresses read off the section forces at one element end, `sec` the
// internal forces on the cut whose outward normal is the element's +x, in
// its own axes {N, Vy, Vz, T, My, Mz} (ElementAxes): what Solve reports per
// end, and what a CalculiX answer's section forces are read through.
EndForces EndForcesOf(const Section& s, const std::array<double, 6>& sec);

struct CaseResult {
  std::string name;
  std::vector<std::array<double, 6>> u;       // per node
  std::vector<std::array<EndForces, 2>> ends; // per element
  std::vector<std::pair<uint64_t, std::array<double, 6>>>
      reactions;         // per
                         // support (by id, summed)
  double residual = 0.0; // |K u - F| / |F|
};

struct Solution {
  std::vector<CaseResult> cases;
  std::string solver = kBeamSolverName;
  int dof = 0;
};

// Element `e`'s axes as columns: x along it (a to b), y and z square to it.
// A section force or a CalculiX beam's section orientation is in these.
glm::dmat3 ElementAxes(const FrameModel& model, int e);

// The rigid motion the supports leave free, in words; empty when none is.
std::string FreeRigidMotion(const FrameModel& model,
                            const std::vector<Support>& supports);

// Solves every case on one factorisation. False with the reason: a free
// rigid motion, two supports in one rigid group, a residual over 1e-6.
bool Solve(const FrameModel& model, const std::vector<Support>& supports,
           const std::vector<CaseLoads>& cases, Solution& out,
           std::string* error);

// A second program's answer (CalculiX: docs/simulation/README.md
// #a-beam-study-on-calculix) made a Solution. Per case, every node's
// translation and every element end's section forces (as EndForcesOf takes
// them) are the other program's; the rotations, which it does not print,
// are this model's answer to those translations (each free rotation solved
// with every translation held where it was given), and each support's
// reaction is what balances the section forces and the loads at its node
// (its rigid group's). False with the reason when the rotations cannot be
// solved.
struct GivenCase {
  std::vector<glm::dvec3> translation;                        // per node
  std::vector<std::array<std::array<double, 6>, 2>> sections; // per element
};
bool CompleteGiven(const FrameModel& model,
                   const std::vector<Support>& supports,
                   const std::vector<CaseLoads>& cases,
                   const std::vector<GivenCase>& given,
                   const std::string& solverName, Solution& out,
                   std::string* error);

// The forces at `points` that carry `force` and `moment` acting at `at`,
// least norm: their sum is the force and their moments about `at` the
// moment, as a bolt group shares a load (forces only). Empty with `error`
// when the points cannot carry the moment (one point under a moment, or
// points on a line under a moment about it).
std::vector<glm::dvec3> SpreadForces(const std::vector<glm::dvec3>& points,
                                     const glm::dvec3& at,
                                     const glm::dvec3& force,
                                     const glm::dvec3& moment,
                                     std::string* error);

// Equal forces at `points` that sum to `torqueNmm` about the axis through
// `origin` along `axis`. Without a `direction`, each is square to the axis
// and to its lever; with one, each is along it, signed by its lever (how a
// frame is twisted through vertical wheel loads). Empty with `error` when
// no point has a lever.
std::vector<glm::dvec3> CoupleForces(const std::vector<glm::dvec3>& points,
                                     const glm::dvec3& origin,
                                     const glm::dvec3& axis, double torqueNmm,
                                     const std::optional<glm::dvec3>& direction,
                                     std::string* error);

// The least-squares rigid rotation (radians) of `nodes` about the axis:
// sum u.(a x r) / sum |a x r|^2.
double RotationAbout(const CaseResult& r, const FrameModel& model,
                     const std::vector<int>& nodes, const glm::dvec3& origin,
                     const glm::dvec3& axis);

// Per member: the largest section forces, the combined stress and where
// along the member it peaks (arc length from its path's start), the factor
// of safety (0: the material has no yield).
// axialMax and axialMin are the axial force SIGNED, tension positive: the
// most tensile and the most compressive along the member (a member in
// compression throughout has both below 0), what an Euler check reads.
// strainEnergyMJ is the work stored in the member, millijoules (N mm): its
// axial, bending, torsion and shear energies over its length.
struct MemberPeak {
  double axial = 0.0, shear = 0.0, torque = 0.0, moment = 0.0;
  double axialMax = 0.0, axialMin = 0.0;
  double combined = 0.0, combinedAtMm = 0.0;
  double fibre = 0.0, fibreAtMm = 0.0;
  double axialStress = 0.0, bendingStress = 0.0;
  double factorOfSafety = 0.0;
  double strainEnergyMJ = 0.0;
};
std::vector<MemberPeak> MemberPeaks(const FrameModel& model,
                                    const CaseResult& r);

// The strain energy of one element of section `s`, length `lengthMm`, from
// the section forces at its two ends (N and the shears linear between them,
// the moments quadratic with the shears as their slopes), mJ.
double ElementEnergyMJ(const Section& s, const Material& m, double lengthMm,
                       const std::array<double, 6>& a,
                       const std::array<double, 6>& b);

// What a case allows a member (docs/simulation/README.md
// #what-a-case-allows), evaluated: MPa, 0 for the member's own yield, and
// how many times its compression its Euler load must be.
struct CaseLimits {
  double allowableMPa = 0.0;
  double bucklingSafety = 1.0;
};
// How much of what its case allows a member uses; at or under 1 it holds.
struct MemberRatios {
  // The combined stress over the allowable. Nullopt: no allowable is stated
  // and the material has no yield.
  std::optional<double> stress;
  // The largest compression, times the factor, over the Euler load: 0 for a
  // member in tension throughout, nullopt for a bent one.
  std::optional<double> buckling;
};
MemberRatios RatiosOf(const ModelMember& m, const MemberPeak& p,
                      const CaseLimits& limits);

// --- the result drawn on the tubes --------------------------------------
// (docs/simulation/README.md#the-result-drawn-on-the-tubes)

// What a member's surface is coloured by: each a field of the element
// ends, interpolated along the member between them.
enum class MemberField {
  Combined,       // EndForces::combined, MPa
  Fibre,          // EndForces::fibre, MPa
  AxialStress,    // N / A, signed (tension positive), MPa
  Bending,        // EndForces::bendingStress, MPa
  AxialForce,     // N, signed (tension positive), N
  FactorOfSafety, // the member's yield over combined (0 yield: none)
  Displacement    // |u| of the surface point, mm
};
// A point of member `member`'s tube surface (its own tessellation's
// vertex): the value of `field` there and its displacement. It is mapped to
// the arc length of its foot on the member's path; its centreline moves as
// the element's ends say (along it linearly, across it the cubic their
// rotations give) and the section turns with the rotation interpolated
// between them, carrying the point's offset from the axis. A point past
// the modelled span (a mitred end drawn long) takes the span end's.
struct SurfaceSample {
  double value = 0.0;
  glm::dvec3 displacement{0.0};
};
SurfaceSample SampleSurface(const FrameModel& model, const CaseResult& r,
                            int member, const glm::dvec3& p, MemberField field);
// The arc length along member `member`'s path of the point of it nearest
// `p`, and that point.
double ArcLengthOn(const FrameModel& model, int member, const glm::dvec3& p,
                   glm::dvec3* foot = nullptr);

} // namespace fem::beam
