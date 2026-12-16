// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// An assembly as a rigid-body model for a physics engine
// (docs/interchange/README.md#exporting-mjcf-and-urdf): bodies, the joints
// that let them move, the equalities that close loops and couple joints,
// the tendons of springs and dampers, actuators for the motion studies'
// drivers, and what could not be said. Pure: the caller (ui/SimExport.h)
// reads the solved assembly into an `Input`; `Build` maps it; the writers
// (core/io/MjcfWriter.h, core/io/UrdfWriter.h) emit it. Everything here is
// SI -- metres, kilograms, seconds, radians -- in the assembly's Z-up world.

#include "core/Occurrence.h" // MateType, RelationKind, MateDof, SpringKind

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace sim {

// How the answer names something of the assembly: its id and, for one
// inside a flexible placement, the placement's id chain (the sub-assembly's
// own id then), as Relation::mateAPath reads one.
struct Ref {
  uint64_t id = 0;
  std::vector<uint64_t> path;
  std::string name;
};

// A row of `not_mapped`: something left out of the model, or held only
// approximately, and why.
struct NotMapped {
  std::string kind; // "mate", "relation", "spring", "route", ...
  Ref ref;
  std::string why;
};

// One part body's mesh placed in the world, at its leaf's placement.
struct GeomIn {
  size_t mesh = 0;       // index into the caller's mesh list
  glm::dmat4 world{1.0}; // the mesh's frame in the world, metres
  glm::dvec4 rgba{0.8, 0.8, 0.8, 1.0};
  bool collide = true; // false: visual only (a spring's or route's part)
};

// A piece of mass, world frame: kg, its centre (m), its inertia about that
// centre on the world's axes (kg m^2).
struct MassIn {
  double kg = 0.0;
  glm::dvec3 centre{0.0};
  glm::dmat3 inertia{0.0};
};

// An occurrence that moves as one: a top-level placement, or a moving
// occurrence inside a flexible one (an expanded occurrence's id is `key`).
struct UnitIn {
  uint64_t key = 0; // never 0: 0 is the world
  Ref ref;
  std::string label; // its path of names, for `merged` and the refusals
  bool grounded = false;
  std::vector<MassIn> masses;
  // Leaves whose mass is unknown (a body with no density): a moving body
  // holding one is refused.
  std::vector<std::string> unknownMass;
  std::vector<GeomIn> geoms;
  // The extent of its geometry (the bounding box's diagonal, m): how far
  // apart a revolute loop closure's two points are.
  double extentM = 0.0;
};

// Two units that cannot move against each other, and why ("rides on",
// "a spring's part"): merged into one body.
struct MergeIn {
  uint64_t a = 0, b = 0;
};

struct RangeIn {
  double lo = 0.0, hi = 0.0;
};

// A mate between two units, as it stands. Frames are each connector's world
// frame (metres); b's = a's * MateAdjustFor(flipped, rotation, offset, dx,
// dy, ballRotation).
struct MateIn {
  uint64_t key = 0; // unique: what relations, springs, drivers name it by
  Ref ref;
  MateType type = MateType::Fastened;
  bool joint = false; // a joint mate (weld, bond, ...): holds, so merges
  uint64_t a = 0, b = 0;
  glm::dmat4 frameA{1.0}, frameB{1.0};
  double rotation = 0.0;                   // rad
  double offset = 0.0, dx = 0.0, dy = 0.0; // m
  std::optional<RangeIn> rotationRange, offsetRange, dxRange, dyRange;
  std::optional<double> coneRad;
};

// A relation, its kind and members. Ratios and coefficients in the app's
// units (radians and millimetres); Build converts.
struct RelationIn {
  Ref ref;
  RelationKind kind = RelationKind::Gear;
  uint64_t mateA = 0, mateB = 0; // MateIn keys
  MateDof dofA = MateDof::Rotation, dofB = MateDof::Rotation;
  double ratio = 1.0;
  struct Term {
    uint64_t mate = 0;
    MateDof dof = MateDof::Rotation;
    double coefficient = 1.0;
  };
  std::vector<Term> terms;
};

// A spring, a damper or a torsion spring. Ends in the world (m) on units.
struct SpringIn {
  Ref ref;
  SpringKind kind = SpringKind::Spring;
  std::string unresolved; // why its ends did not resolve: left out
  uint64_t unitA = 0, unitB = 0;
  glm::dvec3 endA{0.0}, endB{0.0};
  bool table = false;         // a force table: not linear, left out
  double rateNPerM = 0.0;     // spring
  double freeLengthM = 0.0;   // spring
  double preloadN = 0.0;      // spring
  double dampingNsPerM = 0.0; // damper
  double solidLengthM = 0.0;  // the shortest it reaches
  std::optional<double> maxLengthM;
  uint64_t mate = 0;         // torsion: its mate (a MateIn key)
  double rateNmPerRad = 0.0; // torsion
  double freeAngleRad = 0.0; // torsion
  double preloadNm = 0.0;    // torsion
};

// A motion study's driven DOF; `from`/`to` in SI (rad or m).
struct DriverIn {
  Ref study;
  uint64_t mate = 0;
  MateDof dof = MateDof::Rotation;
  double from = 0.0, to = 0.0;
};

// A mate held at a value (SI) by a configuration or a motion study.
// `active` false: written, switched off (a study's hold holds only while
// that study runs).
struct HoldIn {
  Ref owner;             // the configuration or the study
  std::string ownerKind; // "configuration" | "motion_study"
  uint64_t mate = 0;
  MateDof dof = MateDof::Rotation;
  double value = 0.0;
  bool active = true;
};

enum class Collision { Hull, None };
enum class Drivers { Position, Velocity, None };

// The one spelling of each option, refused by (Refuse, don't substitute).
std::optional<Collision> CollisionFromName(const std::string& s);
std::optional<Drivers> DriversFromName(const std::string& s);
const char* CollisionList(); // "hull, none"
const char* DriversList();   // "position, velocity, none"

struct Options {
  Collision collision = Collision::Hull;
  Drivers drivers = Drivers::Position;
  bool floating = false;
  std::optional<double> timestepS;
};

struct Input {
  std::vector<UnitIn> units;
  std::vector<MergeIn> merges;
  std::vector<MateIn> mates;
  std::vector<RelationIn> relations;
  std::vector<SpringIn> springs;
  std::vector<DriverIn> drivers;
  std::vector<HoldIn> holds;
  std::vector<NotMapped> notMapped; // what the caller already left out
};

// ---- The model ----------------------------------------------------------

struct Geom {
  size_t mesh = 0;
  glm::dvec3 pos{0.0}; // in its body's frame
  glm::dquat quat{1.0, 0.0, 0.0, 0.0};
  glm::dvec4 rgba{0.8, 0.8, 0.8, 1.0};
  bool collide = true;
};

struct Joint {
  enum class Type { Hinge, Slide, Ball, Free };
  std::string name;
  Type type = Type::Hinge;
  glm::dvec3 pos{0.0}; // anchor, body frame
  glm::dvec3 axis{0.0, 0.0, 1.0};
  double ref = 0.0;             // the mate's value as exported (rad or m)
  std::optional<RangeIn> range; // a ball's: {0, cone}
  double stiffness = 0.0, springref = 0.0; // a torsion spring
  Ref mate;                                // the mate it moves by
  MateDof dof = MateDof::Rotation;
};

struct Site {
  std::string name;
  glm::dvec3 pos{0.0}; // body frame
};

struct Body {
  std::string name;
  int parent = -1;       // 0 is the world; -1 for the world itself
  glm::dvec3 world{0.0}; // its frame's origin in the world (axes: world's)
  double mass = 0.0;
  glm::dvec3 com{0.0};     // body frame
  glm::dmat3 inertia{0.0}; // about com, body axes
  std::vector<Geom> geoms;
  std::vector<Joint> joints;
  std::vector<Site> sites;
  std::vector<std::string> members; // the occurrences merged into it
};

// An equality `connect`: body1's point `anchor` (body1 frame) held on
// body2's point that coincides with it as exported.
struct Connect {
  int body1 = 0, body2 = 0;
  glm::dvec3 anchor{0.0};
  Ref mate;
};
// joint1 - ref1 = ratio * (joint2 - ref2): a two-mate relation.
struct Coupling {
  std::string joint1, joint2;
  double ratio = 1.0;
  Ref relation;
};
// A fixed tendon sum(coef * joint) held at its length as exported.
struct LinearTendon {
  std::string name;
  std::vector<std::pair<std::string, double>> terms;
  Ref relation;
};
struct SpatialTendon {
  std::string name;
  std::string site1, site2;
  double stiffness = 0.0;    // N/m
  double springlength = 0.0; // m
  double damping = 0.0;      // N s/m
  std::optional<RangeIn> range;
  Ref spring;
};
// joint held at `value` (its own coordinate, not less its ref).
struct Pin {
  std::string name;
  std::string joint;
  double value = 0.0;
  double ref = 0.0;
  bool active = true;
  Ref owner;
  std::string ownerKind;
};
struct Actuator {
  std::string name;
  std::string joint;
  bool velocity = false;
  double kp = 0.0, kv = 0.0;
  std::optional<RangeIn> ctrlrange;
  double ctrl = 0.0; // where the keyframe starts it: the joint as exported
  Ref study;
};
struct Exclude {
  int body1 = 0, body2 = 0;
};

struct Model {
  std::vector<Body> bodies; // [0] the world
  std::vector<Connect> connects;
  std::vector<Coupling> couplings;
  std::vector<LinearTendon> linearTendons;
  std::vector<SpatialTendon> spatialTendons;
  std::vector<Pin> pins;
  std::vector<Actuator> actuators;
  std::vector<Exclude> excludes;
  std::vector<NotMapped> notMapped;
  // The mates that close a loop (held by `connects`): URDF, a tree, lists
  // each as not held.
  std::vector<Ref> loopClosures;
  double timestep = 0.002;
  std::string timestepFrom; // "stated", "springs" or "default"
  Collision collision = Collision::Hull;

  size_t JointCount() const;
  size_t EqualityCount() const; // connects + couplings + tendon holds + pins
};

// A mesh the model's geoms name by index: its asset name and its file, as
// the writers refer to it (relative to the meshes folder).
struct MeshFile {
  std::string name;
  std::string file;
};

// MuJoCo's own default timestep.
inline constexpr double kDefaultTimestepS = 0.002;

// Maps `in`. Refuses -- naming what and why, before anything is written --
// a loop that only a slider, a cylindrical or a planar mate closes, a
// moving body of unknown or no mass, and a body no mate holds to the
// grounded ones (unless `floating`).
std::expected<Model, std::string> Build(const Input& in, const Options& opt);

// A name MJCF and URDF both take: letters, digits, '_', '-', '.'.
std::string XmlName(const std::string& s);

} // namespace sim
