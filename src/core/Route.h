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
struct RouteType {
  std::string name;
  RouteKind kind = RouteKind::Hose;
  double odMm = 0.0;
  double wallMm = 0.0; // hose and rigid; a cable is solid
  // How tight it may bend, to the centreline: one or the other.
  std::optional<double> minBendRadiusMm;
  std::optional<double> minBendRatio;   // times the outside diameter
  std::optional<double> kgPerM;         // unset: its material's density
  std::optional<double> formerRadiusMm; // rigid: the bender's die
  std::string material;                 // a material slug; "" = none
  std::string colour;                   // "#rrggbb"; "" = the material's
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

// The section a route is built with, resolved: from its type, or the
// custom section it states in full.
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
};

// A node as the solve placed it, in the assembly's frame.
struct SolvedNode {
  uint64_t id = 0;
  glm::dvec3 at{0.0};
  std::optional<glm::dvec3> z; // a stop's axis
  bool clip = false;           // a stop mid-run: passed through, not an end
};

// What a route solved to: its centreline and its checks. Transient, on the
// route (Route::solved), never saved.
struct Solved {
  std::vector<SolvedNode> nodes;
  std::vector<glm::dvec3> corners; // rigid: the bent path's corner points
  double formerRadiusMm = 0.0;     // rigid
  double lengthMm = 0.0;           // the centreline's: the cut length
  double minRadiusMm = 0.0;        // the tightest bend, 0 for a straight run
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
    double lengthMm = 0.0;
    double tautMm = 0.0; // flexible: the span's taut length, stubs included
    double minRadiusMm = 0.0;
    std::optional<glm::dvec3> tightestAt;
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
};

// The arc length along `s`'s centreline nearest `p`, and how far `p` is
// from it.
double NearestArcLength(const Solved& s, const glm::dvec3& p,
                        double* distance = nullptr);

} // namespace route
