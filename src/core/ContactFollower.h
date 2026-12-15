// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once
// A follower driven by the SHAPE of its cam
// (docs/assemblies/relations.md#contact): the `contact` relation's geometry.
// Both bodies are cut across the cam's axis in the middle of the width they
// share; at each cam angle the follower is carried along its own path from the
// clear side until it first touches. That 2D solve fills a table over one turn,
// once per geometry, and the assembly solve reads the table as it reads a
// cam's.

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"

#include <glm/glm.hpp>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class TopoDS_Shape;

namespace contact {

// A section's boundary as a polyline whose chords stay within `deflection`
// of the true curves, with each vertex's radius of curvature and its centre
// (radius 0 and centre = the point where the curve is straight).
struct Outline {
  std::vector<glm::dvec2> pts;
  std::vector<std::pair<int, int>> segs;
  std::vector<double> radius; // per vertex; 0 = straight
  std::vector<glm::dvec2> centre;
  std::vector<glm::dvec2> tangent; // unit, along the edge's parameter
  // Per point: the connected boundary (a closed loop, or a wall running
  // round a barrel) it is on, 0.. in order (FindLoops).
  std::vector<int> loop;
  glm::dvec2 lo{0.0}, hi{0.0};
  double Size() const { return glm::length(hi - lo); }
};
// Groups the outline's points into its connected boundaries: segments join
// their ends, and ends that coincide (within 1e-7 of the outline's size) are
// one point.
void FindLoops(Outline& o);
// The outline with only the boundaries in `keep` (or all but them, `except`).
Outline OnlyLoops(const Outline& o, const std::vector<int>& keep,
                  bool except = false);

// A body cut by the cylinder of `radius` about the plane's Z and unrolled:
// (radius * angle from `theta0`, z), the angle in (-pi, pi]; a curve
// crossing the seam is split there. `copies` adds the outline again a
// period (2 pi radius) either side, for a cam that turns past the seam.
Outline UnrolledOutline(const TopoDS_Shape& shape, double radius, double theta0,
                        double deflection, bool copies, std::string* why);

// The section of `shape` (already in the plane frame) by the plane z = `z`.
// Empty `pts` with `*why` set when the plane misses it.
Outline SectionOutline(const TopoDS_Shape& shape, double z, double deflection,
                       std::string* why);

// How the follower moves with its DOF value q. Slide: by q along `dir`
// (unit). Turn: by `sense * q` radians about `pivot`.
struct Path {
  bool turn = false;
  glm::dvec2 dir{1.0, 0.0};
  glm::dvec2 pivot{0.0};
  double sense = 1.0;
};

struct Touch {
  bool found = false;
  double travel = 0.0;    // q at first contact
  glm::dvec2 point{0.0};  // contact point, plane frame
  glm::dvec2 normal{0.0}; // unit, from the cam toward the follower
  glm::dvec2 motion{0.0}; // unit: where the follower's point moves with +q
  double camRadius = 0.0; // signed: + convex, - concave, 0 straight
  double followerRadius = 0.0;
  bool bridge = false; // a second point touches within the tolerance
  glm::dvec2 point2{0.0};
  int camPoint = -1; // a cam point at the touch (its loop says which wall)
};

// Where the cam stands: turned by `angle` (radians, about the plane's +Z)
// and then moved by `shift`.
struct CamPose {
  double angle = 0.0;
  glm::dvec2 shift{0.0};
};

// How the cam moves with its driver a. A disc turns by sense * a about the
// plane's Z. A sliding cam (mate a slides: a follower driven by a sliding
// follower) moves by a * dir, dir a unit vector of the plane.
struct CamMotion {
  bool slide = false;
  double sense = 1.0;
  glm::dvec2 dir{1.0, 0.0};
  // A barrel cam, unrolled: the cam turns, which moves its unrolled cut by
  // a * dir (dir = radius along u), repeating every `period` of a.
  double period = 0.0;
};
CamPose PoseOf(const CamMotion& motion, double a);

// The follower's first contact with the cam at `pose`, approached with q
// moving in the `toward` sense (+1/-1) from clear. A turning follower is
// looked for within half a turn either side of q = `travelRef`.
// With `from`, the follower is carried from q = *from instead of from
// clear: the first wall a captive follower reaches.
Touch FirstTouch(const Outline& cam, const CamPose& pose,
                 const Outline& follower, const Path& path, int toward,
                 double travelRef, double tol,
                 std::optional<double> from = std::nullopt);
// Whether the follower at q crosses the cam's boundary (by more than `tol`
// along its path: lifted that far against `toward` first).
bool Crosses(const Outline& cam, const CamPose& pose, const Outline& follower,
             const Path& path, int toward, double q, double tol);
inline Touch FirstTouch(const Outline& cam, double camAngle,
                        const Outline& follower, const Path& path, int toward,
                        double travelRef, double tol) {
  return FirstTouch(cam, CamPose{camAngle, {0.0, 0.0}}, follower, path, toward,
                    travelRef, tol);
}

// The driver values a table covers. A cam that turns freely: one turn,
// periodic. A cam whose travel is bounded -- a rocker's swing driving a
// second follower, a sliding cam, a mate with limits -- from lo to hi.
struct Domain {
  bool periodic = true;
  double lo = 0.0, hi = 0.0; // when not periodic
};

// The relation's law over one turn of the driver: q at driver angle a
// (radians). Nodes every few degrees, bisected until a cubic through them
// reproduces an exact solve at every interval's midpoint within `tolerance`;
// an interval that keeps failing down to a microradian is a DROP, a step the
// interpolation does not smooth.
struct Table {
  struct Node {
    double a = 0.0, q = 0.0;
    bool drop = false; // the interval to the next node is a drop
  };
  std::vector<Node> nodes; // a in [0, 2pi) (or [lo, hi]), rising
  Domain domain;
  // A drop runs from `a` to `aEnd` (a step resolved no further than a
  // microradian, or a run of them a degree apart: the follower sliding
  // down a step face it cannot fall clear of).
  struct DropAt {
    double a = 0.0, from = 0.0, to = 0.0, aEnd = 0.0;
  };
  std::vector<DropAt> drops;
  std::vector<std::pair<double, double>> bridges; // driver ranges, radians
  double tolerance = 0.0; // q's unit (mm, or radians for a turn)
  double bound = 0.0;     // worst midpoint error found
  std::string error;
};
// The cam moves by `motion`. `toward` as in FirstTouch.
Table BuildTable(const Outline& cam, const CamMotion& motion,
                 const Outline& follower, const Path& path, int toward,
                 double tolerance, const Domain& domain = {});
inline Table BuildTable(const Outline& cam, double camSense,
                        const Outline& follower, const Path& path, int toward,
                        double tolerance) {
  return BuildTable(cam, CamMotion{false, camSense, {1.0, 0.0}}, follower, path,
                    toward, tolerance);
}
// q at driver value `a` and dq/da (a clamped into a bounded domain).
double TableValue(const Table& t, double a, double* slope = nullptr);

// A roller turning on its own pin, rolling on the cam without slip
// (docs/assemblies/relations.md#a-roller-on-its-own-pin). In the cam's frame
// a disc rolling on a curve turns by ds/R + dpsi (s the arc length along the
// cam at the contact, psi the normal's angle), so its angle in the plane is
// psi_plane + s/R; over a drop it is off the cam and held.
struct Roll {
  uint64_t pin = 0;       // the pin mate
  double sense = 1.0;     // the roller's turn in the plane per unit of the pin
  double radius = 0.0;    // mm, the roller's round outline
  glm::dvec2 centre{0.0}; // the roller's centre in the plane, b = 0
  // The roller's angle in the plane at a = 2 pi k / N, k = 0..N (N =
  // theta.size() - 1; over [lo, hi] for a bounded domain), from 0 at the
  // first; one turn advances it by perTurn.
  std::vector<double> theta;
  double perTurn = 0.0;
};

// Everything one relation needs, derived from the assembly and cached on
// the geometry (the bodies' GeometryIds, the frames between them, `toward`).
struct Model {
  uint64_t cam = 0, follower = 0; // occurrences
  bool turn = false;              // the follower's DOF is a rotation
  // The plane frame: mate a's connector on its BASE side, Z the cam's axis,
  // in that occurrence's coordinates; and the base occurrence.
  uint64_t base = 0;
  glm::dmat4 planeInBase{1.0};
  double camSense = 1.0; // motion.sense
  CamMotion motion;
  Path path;
  Outline camOutline, followerOutline;
  double z = 0.0;     // the section's height in the plane frame
  double width = 0.0; // the width the two share along the axis, mm
  // The cam part's coordinates in the plane frame at a = 0, and the bodies
  // that touch (the features that made them).
  glm::dmat4 camInPlane0{1.0};
  // Both bodies as cut, in the plane frame (the cam at a = 0, the follower
  // at b = 0), for the follower check's sections at other heights.
  CADShape camPlaced, followerPlaced;
  uint64_t camBody = 0, followerBody = 0;
  double tolerance = 0.0; // mm: 1e-5 of the smaller outline
  int toward = 1;
  Table table;
  std::optional<Roll> roll; // with a roller on its own pin
  bool slideA = false;      // mate a slides (a sliding cam), else it turns
  // A barrel cam (the follower slides along the cam's axis): both bodies
  // are cut by the cylinder of radius `z` (and `width` is the radial width
  // they share) and unrolled, u = radius * angle from theta0.
  bool barrel = false;
  double theta0 = 0.0;
  // A follower captive in a groove: the pose it was made in (a, b), the
  // wall it rests on as cut (a loop of the full cut, `fullCam`), and the
  // play between the walls over the table, b's unit (a groove open on the
  // other side somewhere has no play there).
  bool grooved = false;
  double grooveA = 0.0, grooveB = 0.0;
  Outline fullCam;
  double playMin = 0.0, playMax = 0.0;
};

// The two bodies cut at `level` across the shared width (a height in the
// plane frame; a barrel's radius), as the model's own cut is: a barrel
// unrolled, a groove's wall picked. False with `*why` when it misses.
bool CutAt(const Model& m, double level, Outline* cam, Outline* follower,
           std::string* why);

// Whether the follower stands captive in a groove at (a, b): clear of the
// cam with walls on both sides along its path. Null with `*why` when the
// relation does not prepare.
std::optional<bool> Captive(const AssemblyDocument& asmDoc, const Relation& r,
                            const assembly::PartResolver& partById, double a,
                            double b, std::string* why);

// The roller's pin at driver angle `a` (radians, the relation's
// rollerPhase excluded): rolling without slip from a = 0. Needs `m.roll`.
double PinValue(const Model& m, double a);

// Where the cam stands at driver value a.
inline CamPose PoseAt(const Model& m, double a) { return PoseOf(m.motion, a); }
// The touch at driver value a, on the model's own cut or on `cam` and
// `follower` cut elsewhere (the follower check's levels).
Touch TouchAt(const Model& m, double a, const Outline* cam = nullptr,
              const Outline* follower = nullptr);
// q at driver value a: the table inside its domain, an exact solve outside
// it (a driver pushed past the travel the table was built for), the
// domain's end where even that finds no touch.
double Value(const Model& m, double a, double* slope = nullptr);

// Why `r` would close a loop of drives (empty when it does not): its
// follower reaching its own cam through the assembly's relations, cams,
// contacts and carries forward, every other relation both ways. Named by
// the relations in it.
std::string DriveCycle(const AssemblyDocument& asmDoc, const Relation& r);

// The model for relation `r` (kind Contact): the outlines, the path and the
// table, from the cache when the geometry is unchanged. Null with `*why`
// set when it cannot be built.
std::shared_ptr<const Model> ModelFor(const AssemblyDocument& asmDoc,
                                      const Relation& r,
                                      const assembly::PartResolver& partById,
                                      std::string* why);

// Why `r` cannot be a contact relation in `asmDoc` (empty when it can): its
// mates, their degrees of freedom, the occurrences each moves, the bodies,
// the planar case, and the bases rigid to each other. Cheap: no geometry
// beyond the bodies' boxes.
std::string ContactProblem(const AssemblyDocument& asmDoc, const Relation& r,
                           const assembly::PartResolver& partById);

// `toward` derived from gravity: the sign of the generalised gravity force
// on b's DOF at the current pose, from the follower's mass centre (and that
// of every occurrence rigid with it). 0 with `*why` when gravity is too
// weak along the DOF to choose (a horizontal slide).
int TowardFromGravity(const AssemblyDocument& asmDoc, const Relation& r,
                      const assembly::PartResolver& partById, std::string* why);

// The occurrences rigid with `occ` (fastened mates, attachments, and every
// fixed occurrence together), `occ` included.
std::vector<uint64_t> RigidGroup(const AssemblyDocument& asmDoc, uint64_t occ);

struct CacheStats {
  size_t builds = 0, hits = 0;
};
CacheStats Stats();

} // namespace contact
