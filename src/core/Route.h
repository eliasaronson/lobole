// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Routes (docs/assemblies/routing.md): a hose, a cable or a hard line run
// between parts of an assembly. This header is the light half -- the kinds,
// the route-type library and a solved route's numbers -- so the document
// model (core/Occurrence.h) and the app state can hold them without the
// solver. The solve is core/RouteSolve.h.

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

// What a route is built as: a hard line bent line-arc-line (rigid), a hollow
// flexible run (hose) or a solid one (cable).
enum class RouteKind { Hose, Cable, Rigid };

namespace route {

// The one spelling of each kind, written and refused by.
const char* KindName(RouteKind k);
// "hose, cable, rigid".
std::string KindNames();
// nullopt for a name that is not one of the three.
std::optional<RouteKind> KindFromName(const std::string& name);

// A run's section as a catalogue entry
// (docs/assemblies/routing.md#route-types): what every commercial router takes
// a run's section from, chosen before routing rather than typed on each route.
// Built in with a datasheet behind each, or the project's own (project.json
// `route_types`).
//
// Besides the runs (a hose, a cable, a rigid line) the library holds what a
// loom is made of (docs/assemblies/routing.md#wires-and-bundles): a WIRE
// (`od_mm` insulated, `gauge_mm2`, `kg_per_m`; a bend of its own optional,
// since the bundle's governs) and a SLEEVE (`wall_mm`, `min_bend_ratio` of
// the bundle it covers, and `kg_per_m` at the size `od_mm` it was weighed
// at: a thin wall's mass goes with its circumference).
enum class TypeRole { Run, Wire, Sleeve };

struct RouteType {
  std::string name;
  TypeRole role = TypeRole::Run;
  RouteKind kind = RouteKind::Hose; // a run's; a wire or sleeve: Cable
  double odMm = 0.0;
  double wallMm = 0.0; // hose and rigid; a cable is solid
  // How tight it may bend, to the centreline: one or the other.
  std::optional<double> minBendRadiusMm;
  std::optional<double> minBendRatio;   // times the outside diameter
  std::optional<double> kgPerM;         // unset: its material's density
  std::optional<double> formerRadiusMm; // rigid: the bender's die
  std::string material;                 // a material slug; "" = none
  std::string colour;                   // "#rrggbb"; "" = the material's
  std::optional<double> gaugeMm2;       // a wire's copper section
  std::string source;                   // the datasheet, in words
  // The numbers were read off the datasheet `source` names; false for one
  // that carries a value nobody has checked against it, which the listing
  // says.
  bool verified = false;
  bool builtIn = false;
  bool operator==(const RouteType&) const = default;
};

// The built-in entries.
const std::vector<RouteType>& BuiltInTypes();

// A library entry's kind as written: a run's kind, or "wire" / "sleeve".
std::string TypeKindName(const RouteType& t);
// "hose, cable, rigid, wire, sleeve".
std::string TypeKindNames();
// Sets `t`'s role and kind from its written kind; false for an unknown one.
bool SetTypeKind(RouteType& t, const std::string& name);

// Why `t` cannot be a library entry, "" when it can: a name, a kind, a
// positive diameter, a wall under the radius (none on a cable), a bend radius
// or ratio (exactly one; nothing assumes one), a former on a rigid type only
// and no tighter than its own minimum, a known material. `materialKnown`
// answers whether a slug is in the material library.
std::string TypeRefusal(const RouteType& t,
                        bool (*materialKnown)(const std::string&));

// The library a project sees: the built-in entries and then its own. A
// project entry may not take a built-in name.
const RouteType* FindType(const std::vector<RouteType>& project,
                          const std::string& name);
// The names nearest `name` ("brake_tube_4_75_cunifer, ..."), for a refusal.
std::string NearTypeNames(const std::vector<RouteType>& project,
                          const std::string& name);

nlohmann::json TypeToJson(const RouteType& t);
// Refuses an unknown key, an unknown kind and a missing field by name.
RouteType TypeFromJson(const nlohmann::json& j);
nlohmann::json TypesToJson(const std::vector<RouteType>& types);
std::vector<RouteType> TypesFromJson(const nlohmann::json& j);

// A loom's wire as resolved: its own numbers, or its library type's.
struct ResolvedWire {
  std::string name;
  uint64_t from = 0, to = 0;
  std::string type;
  double odMm = 0.0;
  std::optional<double> gaugeMm2;
  double kgPerM = 0.0;
  double minBendRadiusMm = 0.0; // its own, 0 = none stated
  std::string colour, partNumber;
};

// The section a route is built with, resolved: from its type, or the
// custom section it states in full -- or, for a loom, from its wires and
// its sleeve (then `odMm` is the trunk's: every wire's bundle).
struct Section {
  std::string type; // the library entry, "" for a custom section
  double odMm = 0.0;
  double wallMm = 0.0;
  double minBendRadiusMm = 0.0; // resolved: a ratio times the diameter
  std::optional<double> minBendRatio;
  double formerRadiusMm = 0.0; // rigid; 0 = the minimum radius
  std::optional<double> kgPerM;
  std::string material;
  std::string colour;
  // A loom (docs/assemblies/routing.md#wires-and-bundles).
  std::vector<ResolvedWire> wires;
  double fill = 0.75;
  std::string sleeve;
  double sleeveWallMm = 0.0, sleeveBendRatio = 0.0;
  double sleeveKgPerM = 0.0, sleeveOdMm = 0.0;
  bool Loom() const { return !wires.empty(); }
  // The bundle of `wireIdx`'s wires: sqrt(sum od^2 / fill) plus the
  // sleeve's two walls.
  double BundleMm(const std::vector<size_t>& wireIdx) const;
  // How tight that bundle bends: the sleeve's ratio of its diameter, or
  // the stiffest wire's own minimum, whichever is larger.
  double BundleBendMm(const std::vector<size_t>& wireIdx) const;
};

// One check of a solved route (docs/assemblies/routing.md#checks): `status`
// is "pass", "fail" or "unchecked" (a stop with no bore has no fit to
// check), and says where the worst place is and what it measured.
struct Check {
  std::string name;   // "bend_radius", "fit", "clip_off_straight"
  std::string status; // "pass" | "fail" | "unchecked"
  double value = 0.0; // what was measured, mm (or degrees, as `note` says)
  double limit = 0.0; // what it is held to
  std::optional<glm::dvec3> where; // the worst place, assembly frame
  uint64_t node = 0;               // the node it is about, 0 = the run
  std::string note;                // the sentence
  // Over a motion study (core/RouteMotion.h): the sample its worst place is
  // at, -1 at the pose the parts stand in now.
  int sample = -1;
  std::optional<std::pair<uint64_t, uint64_t>> span; // for a stated span's row
};

// An axis-aligned box in the assembly's frame; empty until a point is added.
struct Box {
  glm::dvec3 lo{std::numeric_limits<double>::infinity()};
  glm::dvec3 hi{-std::numeric_limits<double>::infinity()};
  bool Empty() const { return lo.x > hi.x; }
  void Add(const glm::dvec3& p) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  void Add(const Box& b) {
    if (!b.Empty()) {
      Add(b.lo);
      Add(b.hi);
    }
  }
  Box Grown(double by) const {
    Box b = *this;
    if (!b.Empty()) {
      b.lo -= glm::dvec3(by);
      b.hi += glm::dvec3(by);
    }
    return b;
  }
  bool Meets(const Box& o) const {
    return !Empty() && !o.Empty() && lo.x <= o.hi.x && hi.x >= o.lo.x &&
           lo.y <= o.hi.y && hi.y >= o.lo.y && lo.z <= o.hi.z && hi.z >= o.lo.z;
  }
};

struct Asked;

// A region as boxes along a run: what a route's solve can read
// (Solved::reads). A tube of boxes rather than one round the whole run, so
// a long diagonal run or a loom across a car reads the bodies near it, not
// everything in its bounding box.
struct Reach {
  std::vector<Box> boxes;
  bool Empty() const { return boxes.empty(); }
  bool Meets(const Box& b) const {
    for (const Box& x : boxes)
      if (x.Meets(b))
        return true;
    return false;
  }
  // `line` (a run's samples, in order) cut into pieces about `pieceMm`
  // long, each piece's box grown by `byMm`.
  void AddLine(const std::vector<glm::dvec3>& line, double pieceMm,
               double byMm) {
    Box b;
    double s = 0.0;
    for (size_t i = 0; i < line.size(); i++) {
      b.Add(line[i]);
      if (i + 1 < line.size())
        s += glm::length(line[i + 1] - line[i]);
      if (s >= pieceMm || i + 1 == line.size()) {
        if (i + 1 < line.size()) // the piece's end starts the next
          b.Add(line[i + 1]);
        boxes.push_back(b.Grown(byMm));
        b = Box{};
        s = 0.0;
      }
    }
  }
};

// A node as the solve placed it, in the assembly's frame.
struct SolvedNode {
  uint64_t id = 0;
  glm::dvec3 at{0.0};
  std::optional<glm::dvec3> z; // a stop's axis
  bool clip = false;           // a stop mid-run: passed through, not an end
  // A soft via: `at` is where the run passes, this far from its point.
  double offsetMm = 0.0;
  bool soft = false;
  double turnedDeg = 0.0; // angle turned from the frame's Z (swivel_deg)
};

// What a route solved to: its centreline and its checks. Transient, on the
// route (Route::solved), never saved.
struct Solved {
  std::vector<SolvedNode> nodes;
  std::vector<glm::dvec3> corners; // rigid: the bent path's corner points
  double formerRadiusMm = 0.0;     // rigid
  double lengthMm = 0.0;           // the centreline's: the cut length
  double minRadiusMm = 0.0;        // the tightest bend, 0 for a straight run
  // Hose and cable, a chain: the run taut (the cubic that bends least, what
  // slack is a share of) and the shortest that keeps its minimum radius
  // (arc-straight-arc per span: what a fixed length must reach), stubs
  // included. 0 on a rigid line and a tree.
  double tautMm = 0.0;
  double reachMm = 0.0;
  struct Bend {
    double angleDeg = 0.0;
    double straightBeforeMm = 0.0;
    double rollDeg = 0.0;
  };
  std::vector<Bend> bends;
  std::vector<Check> checks;
  Section section;
  // "bent" (rigid), "taut", "slack" or "fixed" (hose and cable).
  std::string lengthMode;
  // One per pair of consecutive nodes, in order: its length along the
  // centreline (a stop's stub straight counted in its end's segment), its
  // tightest radius (0 = straight) and where.
  struct Segment {
    uint64_t from = 0, to = 0;
    double diameterMm = 0.0; // the run's (a loom's bundle) along it
    size_t branch = 0;       // the branch it is part of
    double lengthMm = 0.0;
    double tautMm = 0.0;  // flexible: the span's taut length, stubs included
    double reachMm = 0.0; // flexible: the shortest keeping its radius
    double minRadiusMm = 0.0;
    std::optional<glm::dvec3> tightestAt;
    // Consecutive stop node ids bounding this segment's span (unset when an
    // end is not a stop, e.g. a breakout).
    std::optional<std::pair<uint64_t, uint64_t>> span;
  };
  std::vector<Segment> segments;
  // Hose and cable: the centreline as a Curve3D `hermite` holds it.
  std::vector<glm::dvec3> hermitePoints, hermiteTangents;
  // The centreline sampled, with the arc length at each sample, and each
  // node's arc length along it (in `nodes` order): what clip_spacing and
  // insert_route_node read.
  std::vector<glm::dvec3> samples;
  std::vector<double> sampleS;
  std::vector<double> nodeS;
  // The tree in branches (docs/assemblies/routing.md#branching): each a
  // chain between two nodes that are not a run's middle (an end or a
  // breakout), with one diameter -- a wire ends only at an end, so the
  // same wires run its whole length. A chain route is one branch, and its
  // part one Pipe per branch. A rigid line is one branch with no hermite.
  struct Branch {
    std::vector<uint64_t> nodes;
    std::vector<glm::dvec3> hermitePoints, hermiteTangents;
    std::vector<glm::dvec3> samples;
    std::vector<double> sampleS, nodeS;
    double lengthMm = 0.0;
    double diameterMm = 0.0;
    double minBendRadiusMm = 0.0;
    double minRadiusMm = 0.0;    // 0 = straight
    std::optional<double> massG; // the wires' and sleeve's, a loom's
    std::vector<size_t> wires;   // indices into section.wires
  };
  std::vector<Branch> branches;
  // Each wire's run: the nodes along its unique path through the tree and
  // its cut length (that path's segments, plus each end's internal_mm).
  struct WireRun {
    std::vector<uint64_t> path;
    double cutLengthMm = 0.0;
  };
  std::vector<WireRun> wireRuns; // in section.wires order
  // A route that keeps a clearance (docs/assemblies/routing.md#clearance):
  // the steering points the solve added to hold the run off a body -- where
  // the run passes, the place on the run it was moved from, and the body --
  // never nodes of the route; and the box whose bodies the solve could read
  // (its blind run grown by the steer reach, the clearance, the radius and
  // the horizon), what the field key is taken over. Empty without one.
  struct Steered {
    glm::dvec3 at{0.0}, from{0.0};
    std::string body;
  };
  std::vector<Steered> steered;
  Reach reads;
  // What the solve asked within `reads` (core/RouteAsked.h). Null without a
  // clearance, and for a run read from a file: never saved.
  std::shared_ptr<const Asked> asked;
  // Each node's placement as the solve read it (ResolvedNode::frame), in
  // `nodes` order: what its steering points are carried in to another pose.
  std::vector<glm::dmat4> nodeFrames;
};

// The arc length along `s`'s centreline nearest `p`, and how far `p` is
// from it.
double NearestArcLength(const Solved& s, const glm::dvec3& p,
                        double* distance = nullptr);
// The same along one branch's centreline.
double NearestArcLength(const Solved::Branch& b, const glm::dvec3& p,
                        double* distance = nullptr);

} // namespace route
