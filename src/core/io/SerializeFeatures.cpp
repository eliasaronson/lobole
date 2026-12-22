// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/ImportFeature.h"
#include "core/io/Serialization.h"
#include "core/io/SerializationInternal.h"

#include "core/Angles.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/Requirements.h"
#include "core/ThreadStandards.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/BearingFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CopeFeature.h"
#include "core/features/CornerReliefFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FastenerFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/FoldFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HemFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/features/JogFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/NormalCutFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/RefineFeature.h"
#include "core/features/RefoldFeature.h"
#include "core/features/ReplaceFaceFeature.h"
#include "core/features/RetainingRingFeature.h"
#include "core/features/RetainingRingGrooveFeature.h"
#include "core/features/RevolveFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SphericalFeatures.h"
#include "core/features/SplitFeature.h"
#include "core/features/SweepFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/features/UnfoldFeature.h"
#include "core/features/WormFeature.h"
#include "core/parts/BoltJoint.h"
#include "core/sketch/SketchOrientation.h"
#include "core/sketch/SketchSection.h"
#include "core/sketch/SketchText.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>

using nlohmann::json;

namespace {

// An Opening feature's cuts (docs/assemblies/routing.md#the-opening-feature).
json OpeningCutsToJson(const std::vector<opening::Cut>& cuts) {
  json out = json::array();
  for (const opening::Cut& c : cuts) {
    json loops = json::array();
    for (const opening::Loop& l : c.loops) {
      if (l.circle) {
        loops.push_back(
            {{"circle",
              {{"center", {l.center.x, l.center.y}}, {"radius", l.radius}}}});
      } else {
        json pts = json::array();
        for (const glm::dvec2& p : l.points)
          pts.push_back({p.x, p.y});
        loops.push_back({{"points", std::move(pts)}});
      }
    }
    out.push_back({{"plane",
                    {{"origin", Vec3ToJson(c.plane.origin)},
                     {"normal", Vec3ToJson(c.plane.normal)},
                     {"x_dir", Vec3ToJson(c.plane.xDir)}}},
                   {"depth_mm", c.depthMm},
                   {"openings", c.openings},
                   {"loops", std::move(loops)}});
  }
  return out;
}

glm::dvec2 UvFromJson(const json& j) {
  RequireArrayOf(j, 2, "[u, v]");
  return {j.at(0).get<double>(), j.at(1).get<double>()};
}

std::vector<opening::Cut> OpeningCutsFromJson(const json& j) {
  if (!j.is_array())
    throw std::runtime_error("an Opening's `cuts` is a list");
  // The solve writes one cut a face and joins outlines that meet
  // (opening::Merge), so a cut or an outline listed twice is damage. Each is
  // a boolean, or a wire of one: 17 ms a cut, so 49 000 copies of one held
  // the open for a quarter of an hour. The openings a cut serves are left out
  // of the comparison.
  std::set<std::string> seenCuts;
  std::vector<opening::Cut> out;
  for (const json& cj : j) {
    readctx::RefuseUnknownKeys(cj, {"plane", "depth_mm", "openings", "loops"},
                               "opening cut");
    opening::Cut c;
    const json& pj = cj.at("plane");
    readctx::RefuseUnknownKeys(pj, {"origin", "normal", "x_dir"},
                               "opening cut plane");
    c.plane.origin = Vec3FromJson(pj.at("origin"));
    c.plane.normal = Vec3FromJson(pj.at("normal"));
    c.plane.xDir = Vec3FromJson(pj.at("x_dir"));
    if (std::abs(glm::length(c.plane.normal) - 1.0) > 1e-6 ||
        std::abs(glm::length(c.plane.xDir) - 1.0) > 1e-6 ||
        std::abs(glm::dot(c.plane.normal, c.plane.xDir)) > 1e-6)
      throw std::runtime_error("an opening cut's plane needs a unit normal "
                               "and a unit x_dir square to it");
    c.depthMm = cj.at("depth_mm").get<double>();
    if (!(c.depthMm > 0.0))
      throw std::runtime_error("an opening cut's depth_mm must be over 0");
    c.openings = cj.at("openings").get<std::vector<uint64_t>>();
    std::set<std::string> seenLoops;
    for (const json& lj : cj.at("loops")) {
      if (!seenLoops.insert(lj.dump()).second)
        throw std::runtime_error("an opening cut lists one outline twice");
      readctx::RefuseUnknownKeys(lj, {"circle", "points"}, "opening loop");
      opening::Loop l;
      if (lj.contains("circle") == lj.contains("points"))
        throw std::runtime_error(
            "an opening loop is a `circle` or `points`, one of them");
      if (lj.contains("circle")) {
        const json& k = lj.at("circle");
        readctx::RefuseUnknownKeys(k, {"center", "radius"}, "opening circle");
        l.circle = true;
        l.center = UvFromJson(k.at("center"));
        l.radius = k.at("radius").get<double>();
        if (!(l.radius > 0.0))
          throw std::runtime_error("an opening circle's radius must be over 0");
      } else {
        for (const json& q : lj.at("points"))
          l.points.push_back(UvFromJson(q));
        if (l.points.size() < 3)
          throw std::runtime_error("an opening outline needs three points");
      }
      c.loops.push_back(std::move(l));
    }
    if (!seenCuts
             .insert(
                 json::array({pj, cj.at("depth_mm"), cj.at("loops")}).dump())
             .second)
      throw std::runtime_error("an Opening's `cuts` lists one cut twice");
    out.push_back(std::move(c));
  }
  return out;
}

// A snap hook's sizes with their keys, for the writer and the reader alike.
template <class Hook> auto SnapHookSizes(Hook& h) {
  using V =
      std::conditional_t<std::is_const_v<Hook>, const ExprValue, ExprValue>;
  return std::array<std::pair<const char*, V*>, 12>{{
      {"length_mm", &h.length},
      {"thickness_mm", &h.thickness},
      {"tip_thickness_mm", &h.tipThickness},
      {"width_mm", &h.width},
      {"undercut_mm", &h.undercut},
      {"lip_mm", &h.lip},
      {"root_radius_mm", &h.rootRadius},
      {"catch_thickness_mm", &h.catchThickness},
      {"insertion_deg", &h.insertionDeg},
      {"retention_deg", &h.retentionDeg},
      {"design_factor", &h.designFactor},
      {"friction", &h.friction},
  }};
}

json EntityToJson(const sketch::Entity& entity) {
  json j = std::visit(
      [](const auto& e) -> json {
        using T = std::decay_t<decltype(e)>;
        if constexpr (std::is_same_v<T, sketch::Point>) {
          return {{"type", "point"}, {"p", Vec2ToJson(e.p)}};
        } else if constexpr (std::is_same_v<T, sketch::Line>) {
          return {
              {"type", "line"}, {"a", Vec2ToJson(e.a)}, {"b", Vec2ToJson(e.b)}};
        } else if constexpr (std::is_same_v<T, sketch::Circle>) {
          return {{"type", "circle"},
                  {"center", Vec2ToJson(e.center)},
                  {"radius", e.radius}};
        } else if constexpr (std::is_same_v<T, sketch::Arc>) {
          return {{"type", "arc"},
                  {"center", Vec2ToJson(e.center)},
                  {"radius", e.radius},
                  {"start_angle", e.startAngle},
                  {"end_angle", e.endAngle}};
        } else if constexpr (std::is_same_v<T, sketch::Ellipse>) {
          return {{"type", "ellipse"},
                  {"center", Vec2ToJson(e.center)},
                  {"r_major", e.rMajor},
                  {"r_minor", e.rMinor},
                  {"rotation", e.rotation}};
        } else if constexpr (std::is_same_v<T, sketch::EllipseArc>) {
          return {{"type", "ellipse_arc"},  {"center", Vec2ToJson(e.center)},
                  {"r_major", e.rMajor},    {"r_minor", e.rMinor},
                  {"rotation", e.rotation}, {"start_param", e.startParam},
                  {"end_param", e.endParam}};
        } else if constexpr (std::is_same_v<T, sketch::Text>) {
          json t = {{"type", "text"},
                    {"text", e.text},
                    {"font", e.font},
                    {"height", e.height},
                    {"anchor", Vec2ToJson(e.anchor)},
                    {"angle", e.angle},
                    {"halign", sketch::TextHAlignName(e.halign)},
                    {"valign", sketch::TextVAlignName(e.valign)}};
          if (e.spacing != 0.0)
            t["spacing"] = e.spacing;
          return t;
        } else { // BSpline
          json poles = json::array();
          for (const glm::dvec2& p : e.poles)
            poles.push_back(Vec2ToJson(p));
          json sp = {{"type", "spline"},
                     {"poles", std::move(poles)},
                     {"degree", e.degree}};
          // v232: written only when not the clamped-uniform vector an
          // absent `knots` means, so every older spline writes as it did.
          if (!e.knots.empty() &&
              e.knots !=
                  sketch::ClampedUniformKnots(static_cast<int>(e.poles.size()),
                                              sketch::BSplineDegree(e)))
            sp["knots"] = e.knots;
          return sp;
        }
      },
      entity);
  j["id"] = sketch::EntityId(entity);
  if (sketch::IsConstruction(entity))
    j["construction"] = true; // omit when false to keep JSON compact
  return j;
}

// Radians from whichever spelling the caller used, refusing both at once.
//
// Mirrors RemoteAssembly's MateRotationRadians, and is here for the same
// reason it is there: the bug is never the unit, it is a field that NAMES no
// unit in an API whose other angles all do — Revolve.angle_deg,
// Pattern.angle_deg, Frame.rotation_deg, a cam relation's duration_deg. A
// mate's `rotation` read that way pinned a linkage to 60 radians and was
// diagnosed as a loop-solver branch bug twice. A sketch arc read that way
// builds a plausible arc of the wrong size and says nothing at all. These
// looked like the last angles in the API still naming no unit. They were not:
// `pattern`'s per-step angle, `set_reference_image.rotation` and
// `add_constraint.value` followed on 2026-09-10
// (docs/conventions.md#units-and-angles), and tests/rpc_units_gate.py is what
// stops the next one.

double AngleRadians(const json& j, const char* radKey, const char* degKey) {
  const bool hasRad = j.contains(radKey);
  const bool hasDeg = j.contains(degKey);
  if (hasRad && hasDeg)
    throw std::runtime_error(std::string("pass ") + radKey + " (radians) or " +
                             degKey + " (degrees), not both");
  if (hasDeg)
    return angles::ToRadians(j.at(degKey).get<double>());
  if (!hasRad)
    throw std::runtime_error(
        std::string("missing ") + radKey + " (RADIANS) or " + degKey +
        " (degrees) — describe sketch_entity_types[] lists every field");
  return j.at(radKey).get<double>();
}

// The same, for an angle that may legitimately be absent (a constraint driven
// by `expr` carries no literal), and which is a PINNED angle rather than a
// sweep — so more than a full turn is not a wrapped arc to be measured, it is
// a number that was meant as degrees. Refusing names the likely cause; the
// alternative is a sketch that solves to a plausible wrong shape.
double AngleRadians(const json& j, const char* radKey, const char* degKey,
                    double absent) {
  if (!j.contains(radKey) && !j.contains(degKey))
    return absent;
  const double rad = AngleRadians(j, radKey, degKey);
  if (j.contains(radKey) && !angles::IsPlausibleSweep(rad))
    throw std::runtime_error(
        std::string(radKey) + " is RADIANS and " + std::to_string(rad) +
        " is more than a full turn — pass " + degKey + " to say degrees");
  // In degrees too: the writer writes radians, and more than a full turn
  // would be refused by the next read of the document's own save.
  if (!angles::IsPlausibleSweep(rad))
    throw std::runtime_error(std::string(degKey) + " " + j.at(degKey).dump() +
                             " is more than a full turn");
  return rad;
}

// An ellipse's r_major or r_minor, refused unless 0 < r_minor <= r_major
// (v155). The solver measures the major axis from the focus and OCC's
// gp_Elips will not build the other order, so a swapped pair would load,
// look like an ellipse, and fail at the first extrude -- or worse, have its
// axis ends (which 3..6) mean the other axis.
double EllipseRadius(const json& j, bool major) {
  const double a = j.at("r_major").get<double>();
  const double b = j.at("r_minor").get<double>();
  if (!(b > 0.0) || !(a >= b)) {
    std::ostringstream why;
    why << j.at("type").get<std::string>() << " needs 0 < r_minor <= r_major, "
        << "got r_major " << a << ", r_minor " << b
        << " — for an ellipse longer across than along `rotation`, swap the "
           "radii and add 90 degrees to the rotation";
    throw std::runtime_error(why.str());
  }
  return major ? a : b;
}

sketch::Entity EntityFromJson(const json& j) {
  const std::string type = j.at("type").get<std::string>();
  // Pre-v4 files have no "id"; leave it 0 so Load can detect and migrate.
  // One that is there is a whole number above 0 that fits the id: a 0 read
  // as "pre-v4" renumbered every entity of a modern sketch.
  if (j.contains("id") &&
      (!readctx::IsWhole(j.at("id")) || j.at("id").get<uint64_t>() == 0 ||
       j.at("id").get<uint64_t>() > UINT32_MAX))
    throw std::runtime_error("sketch entity id " + j.at("id").dump() +
                             " is not a whole number above 0");
  const uint32_t id = j.value("id", uint32_t{0});
  // kSketchEntityTypes is the authority. Rejecting an untabled type BEFORE
  // the chain is what makes a branch-without-a-row unreachable, so an entity
  // cannot load, save and regenerate perfectly while being invisible to
  // `describe` — the failure kFeatureTypes was given the same guard for.
  // "rect" is expanded by FeatureFromJson before it reaches here.
  if (type != "rect") {
    std::string known;
    bool listed = false;
    for (const DocumentIO::SketchEntityInfo& info :
         DocumentIO::SketchEntityTypes()) {
      known += (known.empty() ? "" : ", ") + std::string(info.type);
      listed = listed || type == info.type;
    }
    if (!listed)
      throw std::runtime_error("Unknown sketch entity type: " + type +
                               ". Known types: " + known);
  }
  sketch::Entity e;
  if (type == "point") {
    e = sketch::Point{Vec2FromJson(j.at("p"))};
  } else if (type == "line") {
    e = sketch::Line{Vec2FromJson(j.at("a")), Vec2FromJson(j.at("b"))};
  } else if (type == "circle") {
    e = sketch::Circle{Vec2FromJson(j.at("center")),
                       j.at("radius").get<double>()};
  } else if (type == "arc") {
    const double start = AngleRadians(j, "start_angle", "start_angle_deg");
    const double end = AngleRadians(j, "end_angle", "end_angle_deg");
    // Refused on GEOMETRY, not on a guess about units: a sweep of more than a
    // full turn is a circle, so it is not a drawable arc whatever the caller
    // meant. But the overwhelmingly likely cause is degrees in a radian
    // field, so the message says so rather than making them work it out.
    const double sweep = std::abs(end - start);
    if (sweep > angles::kTwoPi + 1e-9) {
      std::ostringstream why;
      why << "arc sweeps " << sweep << " rad (" << angles::ToDegrees(sweep)
          << " degrees), which is more than one full turn — start_angle and "
             "end_angle are RADIANS. Did you mean start_angle_deg / "
             "end_angle_deg?";
      throw std::runtime_error(why.str());
    }
    e = sketch::Arc{Vec2FromJson(j.at("center")), j.at("radius").get<double>(),
                    start, end};
  } else if (type == "ellipse") {
    e = sketch::Ellipse{Vec2FromJson(j.at("center")), EllipseRadius(j, true),
                        EllipseRadius(j, false),
                        AngleRadians(j, "rotation", "rotation_deg")};
  } else if (type == "ellipse_arc") { // v46
    // start_param/end_param are the ellipse PARAMETER, not an angle from the
    // centre, so they get no _deg twin — naming one would be a lie about what
    // the number means. A full-turn sweep is legal here for the same reason.
    e = sketch::EllipseArc{Vec2FromJson(j.at("center")),
                           EllipseRadius(j, true),
                           EllipseRadius(j, false),
                           AngleRadians(j, "rotation", "rotation_deg"),
                           j.at("start_param").get<double>(),
                           j.at("end_param").get<double>()};
  } else if (type == "spline") { // v40
    sketch::BSpline bs;
    // A pole is addressed as `which` (uint8_t): 255 at most, or a
    // reference past that names another pole (and a million of them took
    // minutes to solve).
    if (j.at("poles").size() > 255)
      throw std::runtime_error("a spline has at most 255 poles; this one "
                               "has " +
                               std::to_string(j.at("poles").size()));
    for (const auto& pj : j.at("poles"))
      bs.poles.push_back(Vec2FromJson(pj));
    bs.degree = j.value("degree", 3);
    if (j.contains("knots")) { // v232
      const json& kj = j.at("knots");
      if (!kj.is_array())
        throw std::runtime_error("spline knots must be an array of numbers");
      for (const json& k : kj) {
        if (!k.is_number())
          throw std::runtime_error("spline knots must be an array of "
                                   "numbers, not " +
                                   k.dump());
        bs.knots.push_back(k.get<double>());
      }
      if (bs.knots.empty())
        throw std::runtime_error("spline knots are empty: leave the key out "
                                 "for the clamped-uniform vector");
      if (const std::string why = sketch::SplineKnotsRefusal(bs); !why.empty())
        throw std::runtime_error("spline: " + why);
      if (bs.knots ==
          sketch::ClampedUniformKnots(static_cast<int>(bs.poles.size()),
                                      sketch::BSplineDegree(bs)))
        bs.knots.clear(); // the default, spelled out
    }
    e = std::move(bs);
  } else if (type == "text") { // v137
    // Refused, never substituted: an unknown font or alignment word that
    // loaded as the default would build a plausible label in the wrong face
    // or the wrong place (docs/sketching/README.md#text).
    sketch::Text t;
    t.text = j.at("text").get<std::string>();
    if (t.text.find('\n') != std::string::npos ||
        t.text.find('\r') != std::string::npos)
      throw std::runtime_error("text is one line: a newline is refused (use "
                               "a second label)");
    t.font = j.value("font", std::string("sans"));
    if (!sketch::IsKnownTextFont(t.font))
      throw std::runtime_error("unknown font \"" + t.font +
                               "\" — the bundled fonts are " +
                               sketch::TextFontList());
    if (!j.contains("height"))
      throw std::runtime_error("text needs a height: the CAP height, mm");
    t.height = j.at("height").get<double>();
    if (!(t.height > 0.0))
      throw std::runtime_error("text height must be positive (the CAP "
                               "height, mm)");
    t.anchor = Vec2FromJson(j.at("anchor"));
    t.angle = AngleRadians(j, "angle", "angle_deg", 0.0);
    const std::string h = j.value("halign", std::string("left"));
    const auto ha = sketch::ParseTextHAlign(h);
    if (!ha)
      throw std::runtime_error("unknown halign \"" + h + "\" — one of " +
                               sketch::kTextHAlignWords);
    t.halign = *ha;
    const std::string v = j.value("valign", std::string("baseline"));
    const auto va = sketch::ParseTextVAlign(v);
    if (!va)
      throw std::runtime_error("unknown valign \"" + v + "\" — one of " +
                               sketch::kTextVAlignWords);
    t.valign = *va;
    t.spacing = j.value("spacing", 0.0);
    e = std::move(t);
  } else if (type == "rect") {
    // A rect is expanded into four lines where a sketch's own entity list is
    // read (FeatureFromJson); anywhere else (a derived snapshot) holds the
    // lines it expanded into, never the rect.
    throw std::runtime_error(
        "a \"rect\" entity is accepted only in a sketch's own entities[], "
        "where it is expanded into four lines; send the lines here");
  } else {
    // "rect" is intercepted and expanded in FeatureFromJson (pre-v5 rigid
    // rectangles become four lines); anything else is unknown. Decision-
    // complete, like the feature-type refusal: name the vocabulary so the
    // correction needs no second round-trip.
    // A row with no branch lands here; the guard at the top of this function
    // catches the other direction. test_serialization.cpp pins both.
    throw std::runtime_error("Sketch entity type \"" + type +
                             "\" is documented but has no branch for it");
  }
  {
    // The keys every entity carries, its type's own, and any `_expr` key:
    // FeatureFromJson's Sketch branch refuses an `_expr` this entity does
    // not take, naming the ones it does.
    std::vector<std::string_view> accepted = {"type", "id", "construction"};
    static const std::map<std::string, std::vector<std::string_view>,
                          std::less<>>
        kEntityKeys = {
            {"point", {"p"}},
            {"line", {"a", "b"}},
            {"circle", {"center", "radius"}},
            {"arc",
             {"center", "radius", "start_angle", "start_angle_deg", "end_angle",
              "end_angle_deg"}},
            {"ellipse",
             {"center", "r_major", "r_minor", "rotation", "rotation_deg"}},
            {"ellipse_arc",
             {"center", "r_major", "r_minor", "rotation", "rotation_deg",
              "start_param", "end_param"}},
            {"spline", {"poles", "degree", "knots"}},
            {"text",
             {"text", "font", "height", "anchor", "angle", "angle_deg",
              "halign", "valign", "spacing"}},
        };
    if (const auto it = kEntityKeys.find(type); it != kEntityKeys.end())
      accepted.insert(accepted.end(), it->second.begin(), it->second.end());
    for (auto it = j.begin(); it != j.end(); ++it)
      if (it.key().ends_with("_expr"))
        accepted.push_back(it.key());
    readctx::RefuseUnknownKeys(j, accepted, "sketch entity '" + type + "'");
  }
  sketch::SetEntityId(e, id);
  sketch::SetConstruction(e, j.value("construction", false));
  return e;
}

const char* ConstraintKindToString(sketch::ConstraintKind k) {
  using K = sketch::ConstraintKind;
  switch (k) {
  case K::Coincident:
    return "coincident";
  case K::Horizontal:
    return "horizontal";
  case K::Vertical:
    return "vertical";
  case K::Parallel:
    return "parallel";
  case K::Perpendicular:
    return "perpendicular";
  case K::Equal:
    return "equal";
  case K::Distance:
    return "distance";
  case K::Radius:
    return "radius";
  case K::Angle:
    return "angle";
  case K::Tangent:
    return "tangent";
  case K::PointOnLine:
    return "point_on_line";
  case K::Symmetric:
    return "symmetric";
  case K::Midpoint:
    return "midpoint";
  case K::Fixed:
    return "fixed";
  case K::Concentric:
    return "concentric";
  case K::Collinear:
    return "collinear";
  case K::DistanceX:
    return "distance_x";
  case K::DistanceY:
    return "distance_y";
  case K::Diameter:
    return "diameter";
  case K::DistancePL:
    return "distance_pl";
  case K::Curvature: // v191
    return "curvature";
  case K::ArcLength: // v191
    return "arc_length";
  case K::SplineJoint: // v233
    return "smooth";
  }
  return "coincident";
}

sketch::ConstraintKind ConstraintKindFromString(const std::string& s) {
  using K = sketch::ConstraintKind;
  if (s == "coincident")
    return K::Coincident;
  if (s == "horizontal")
    return K::Horizontal;
  if (s == "vertical")
    return K::Vertical;
  if (s == "parallel")
    return K::Parallel;
  if (s == "perpendicular")
    return K::Perpendicular;
  if (s == "equal")
    return K::Equal;
  if (s == "distance")
    return K::Distance;
  if (s == "radius")
    return K::Radius;
  if (s == "angle")
    return K::Angle;
  if (s == "tangent")
    return K::Tangent;
  if (s == "point_on_line")
    return K::PointOnLine;
  if (s == "symmetric")
    return K::Symmetric;
  if (s == "midpoint")
    return K::Midpoint;
  if (s == "fixed")
    return K::Fixed;
  if (s == "concentric")
    return K::Concentric;
  if (s == "collinear")
    return K::Collinear;
  if (s == "distance_x")
    return K::DistanceX;
  if (s == "distance_y")
    return K::DistanceY;
  if (s == "diameter")
    return K::Diameter;
  if (s == "distance_pl")
    return K::DistancePL;
  if (s == "curvature")
    return K::Curvature;
  if (s == "arc_length")
    return K::ArcLength;
  if (s == "smooth")
    return K::SplineJoint;
  throw std::runtime_error("Unknown constraint kind: " + s);
}

json ConstraintToJson(const sketch::Constraint& c) {
  json j = {{"kind", ConstraintKindToString(c.kind)},
            {"a", {c.a.entity, c.a.which}},
            {"b", {c.b.entity, c.b.which}},
            {"value", c.value}};
  if (!c.valueExpr.empty()) // literals stay plain numbers (v11)
    j["expr"] = c.valueExpr;
  if (c.driven) // v177; `value` is then the measure (the sketch writes it)
    j["driven"] = true;
  if (c.kind == sketch::ConstraintKind::Symmetric) // only Symmetric uses c
    j["c"] = {c.c.entity, c.c.which};
  if (sketch::IsDimension(c.kind) &&
      (c.labelOffset.x != 0 || c.labelOffset.y != 0))
    j["label"] = Vec2ToJson(c.labelOffset);
  return j;
}

// A sketch entity id, read into the uint32_t it is stored in: whole and in
// range. nlohmann narrows 2^53 + 1 to 1 with no word, which named another
// entity (a mirror's axis read as entity 1).
uint32_t EntityIdFromJson(const json& v, const std::string& what) {
  if (!readctx::IsWhole(v) || v.get<uint64_t>() > UINT32_MAX)
    throw std::runtime_error(what + " " + v.dump() + " is not an entity id");
  return v.get<uint32_t>();
}

// A constraint's point reference, [entity, which]: exactly that, each in the
// range it is stored in. A third element, or a `which` of 300 read through
// uint8_t as 44, was a different point with no word.
sketch::PointRef PointRefFromJson(const json& r, const char* key) {
  RequireArrayOf(r, 2, "[entity, which]");
  if (!readctx::IsWhole(r[0]) || !readctx::IsWhole(r[1]) ||
      r[0].get<uint64_t>() > UINT32_MAX || r[1].get<uint64_t>() > 255)
    throw std::runtime_error(std::string(key) + ": " + r.dump() +
                             " is not [entity id, point index 0-255]");
  return {r[0].get<uint32_t>(), r[1].get<uint8_t>()};
}

sketch::Constraint ConstraintFromJson(const json& j) {
  readctx::RefuseUnknownKeys(
      j,
      {"kind", "a", "b", "c", "value", "value_deg", "expr", "label", "driven"},
      "sketch constraint");
  sketch::Constraint c;
  c.kind = ConstraintKindFromString(j.at("kind").get<std::string>());
  c.a = PointRefFromJson(j.at("a"), "a");
  c.b = PointRefFromJson(j.at("b"), "b");
  // An angle takes `value` (RADIANS, what the file stores and the solver
  // works in) or `value_deg`, matching add_constraint and the arc parser
  // above. Input only — ConstraintToJson still writes `value` alone, so no
  // format bump is owed. Every other dimension kind is millimetres, where
  // there is nothing to confuse.
  c.value = c.kind == sketch::ConstraintKind::Angle
                ? AngleRadians(j, "value", "value_deg", 0.0)
                : j.value("value", 0.0);
  // absent (pre-v11) = literal
  c.valueExpr = j.contains("expr") ? ExprTextFromJson(j.at("expr"), "expr")
                                   : std::string{};
  if (j.contains("c"))
    c.c = PointRefFromJson(j.at("c"), "c");
  if (j.contains("label"))
    c.labelOffset = Vec2FromJson(j.at("label"));
  // v177: a driven (reference) dimension. Only a dimension measures
  // something, and a driven one has no input, so neither half is guessed
  // at (docs/sketching/README.md#constraints).
  if (j.contains("driven")) {
    if (!j.at("driven").is_boolean())
      throw std::runtime_error("constraint \"driven\" must be true or false");
    c.driven = j.at("driven").get<bool>();
  }
  if (c.driven && !sketch::IsDimension(c.kind))
    throw std::runtime_error(
        std::string("a ") + ConstraintKindToString(c.kind) +
        " constraint cannot be driven: only the dimension kinds can (distance, "
        "distance_x, distance_y, distance_pl, radius, diameter, angle, "
        "arc_length)");
  if (c.driven && !c.valueExpr.empty())
    throw std::runtime_error(
        "a driven dimension measures the sketch, so it cannot carry an "
        "expression (\"" +
        c.valueExpr + "\"); make it driving to drive it");
  return c;
}

json DerivedOpToJson(const sketch::DerivedOp& op) {
  json insts = json::array();
  for (const auto& in : op.instances)
    insts.push_back({{"source", in.sourceId}, {"k", in.k}, {"gen", in.genId}});
  json j = {{"kind",
             op.kind == sketch::DerivedKind::CircularPattern
                 ? "circular_pattern"
             : op.kind == sketch::DerivedKind::LinkedCopy ? "linked_copy" // v35
             : op.kind == sketch::DerivedKind::Mirror     ? "mirror"      // v51
                                                          : "linear_pattern"},
            {"source_ids", op.sourceIds},
            {"vec", Vec2ToJson(op.vec)},
            {"scalar", op.scalar},
            {"count", op.count.value},
            {"instances", insts}};
  // v222: the texts beside them, the step angle's in degrees
  // (docs/sketching/README.md#patterns-that-are-expressions).
  WriteExprTexts(j, "vec", {op.vecExpr[0], op.vecExpr[1]});
  WriteExprText(j, "scalar", op.scalarExpr);
  WriteExprText(j, "count", op.count.expr);
  // v50: 2D linear grid; omitted = 1D (back-compat). A bound count2 is
  // written whatever it comes out as, so its text is kept.
  if (op.count2 > 1 || op.count2.Bound()) {
    j["vec2"] = Vec2ToJson(op.vec2);
    WriteExprTexts(j, "vec2", {op.vec2Expr[0], op.vec2Expr[1]});
    WriteExpr(j, "count2", op.count2);
  }
  if (op.axisEntity != 0) // v51: mirror axis
    j["axis_entity"] = op.axisEntity;
  if (op.centerEntity != 0) { // v51: circular centre reference
    j["center_entity"] = op.centerEntity;
    j["center_which"] = static_cast<int>(op.centerWhich);
  }
  if (op.sourceSketchId != 0)
    j["source_sketch_id"] = op.sourceSketchId;
  return j;
}

// Refused, naming the kinds, rather than read as a linear pattern: a
// misspelled kind would load, draw a plausible grid and be wrong
// (docs/conventions.md#refuse-dont-substitute).
HoleKind HoleKindFromString(const std::string& kind) {
  if (kind == "simple")
    return HoleKind::Simple;
  if (kind == "counterbore")
    return HoleKind::Counterbore;
  if (kind == "countersink")
    return HoleKind::Countersink;
  throw std::runtime_error("unknown hole_kind: " + kind +
                           "; kinds: simple, counterbore, countersink");
}

const char* HoleKindToString(HoleKind kind) {
  switch (kind) {
  case HoleKind::Counterbore:
    return "counterbore";
  case HoleKind::Countersink:
    return "countersink";
  case HoleKind::Simple:
    break;
  }
  return "simple";
}

sketch::DerivedKind DerivedKindFromString(const std::string& kind) {
  if (kind == "linear_pattern")
    return sketch::DerivedKind::LinearPattern;
  if (kind == "circular_pattern")
    return sketch::DerivedKind::CircularPattern;
  if (kind == "linked_copy") // v35
    return sketch::DerivedKind::LinkedCopy;
  if (kind == "mirror") // v51
    return sketch::DerivedKind::Mirror;
  throw std::runtime_error("unknown sketch derived op kind: " + kind +
                           "; kinds: linear_pattern, circular_pattern, "
                           "mirror, linked_copy");
}

sketch::ExternalKind ExternalKindFromString(const std::string& kind) {
  if (kind == "face")
    return sketch::ExternalKind::Face;
  if (kind == "edge")
    return sketch::ExternalKind::Edge;
  if (kind == "section") // v214
    return sketch::ExternalKind::Section;
  throw std::runtime_error("unknown sketch external reference kind: " + kind +
                           "; kinds: face, edge, section");
}

sketch::DerivedOp DerivedOpFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j,
                             {"kind", "source_sketch_id", "source_ids", "vec",
                              "vec_expr", "scalar", "scalar_expr", "count",
                              "count_expr", "vec2", "vec2_expr", "count2",
                              "count2_expr", "axis_entity", "center_entity",
                              "center_which", "instances"},
                             "sketch derived op");
  sketch::DerivedOp op;
  op.kind = DerivedKindFromString(j.at("kind").get<std::string>());
  op.sourceSketchId = IdField(j, "source_sketch_id", false);
  for (const auto& s : j.at("source_ids"))
    op.sourceIds.push_back(EntityIdFromJson(s, "sketch derived op source_ids"));
  op.vec = Vec2FromJson(j.at("vec"));
  op.scalar = j.at("scalar").get<double>();
  // Whole counts: get<int>() truncates, so a count of 2.5 read as 2.
  for (const char* key : {"count", "count2"})
    if (j.contains(key) && !readctx::IsWhole(j.at(key)))
      throw std::runtime_error("sketch derived op " + std::string(key) + " " +
                               j.at(key).dump() + " is not a whole number");
  op.count = j.at("count").get<int>();
  op.count.expr = ReadExprText(j, "count");
  op.scalarExpr = ReadExprText(j, "scalar");
  {
    const std::vector<std::string> t = ReadExprTexts(j, "vec", 2);
    op.vecExpr = {t[0], t[1]};
  }
  if (j.contains("vec2")) { // v50: 2D linear grid
    op.vec2 = Vec2FromJson(j.at("vec2"));
    const std::vector<std::string> t = ReadExprTexts(j, "vec2", 2);
    op.vec2Expr = {t[0], t[1]};
  }
  op.count2 = j.value("count2", 1);
  op.count2.expr = ReadExprText(j, "count2");
  // v51
  if (j.contains("axis_entity"))
    op.axisEntity =
        EntityIdFromJson(j.at("axis_entity"), "sketch derived op axis_entity");
  if (j.contains("center_entity"))
    op.centerEntity = EntityIdFromJson(j.at("center_entity"),
                                       "sketch derived op center_entity");
  if (j.contains("center_which") &&
      (!readctx::IsWhole(j.at("center_which")) ||
       j.at("center_which").get<uint64_t>() > 255))
    throw std::runtime_error("sketch derived op center_which " +
                             j.at("center_which").dump() +
                             " is not a point index 0-255");
  op.centerWhich = static_cast<uint8_t>(j.value("center_which", 0));
  for (const auto& in : j.at("instances")) {
    readctx::RefuseUnknownKeys(in, {"source", "k", "gen"},
                               "sketch derived op instance");
    // Entity ids and a copy index, whole: a gen of 1.5 read as 1 made a
    // copy of the source its own copy.
    for (const char* key : {"source", "k", "gen"})
      if (!readctx::IsWhole(in.at(key)) ||
          in.at(key).get<uint64_t>() > UINT32_MAX ||
          (std::string_view(key) != "k" && in.at(key).get<uint64_t>() == 0))
        throw std::runtime_error(
            "sketch derived op instance: " + std::string(key) + " " +
            in.at(key).dump() + " is not " +
            (std::string_view(key) == "k" ? "a copy index" : "an entity id"));
    for (const auto& seen : op.instances)
      if (seen.sourceId == in.at("source").get<uint32_t>() &&
          seen.k == in.at("k").get<int>())
        throw std::runtime_error("sketch derived op: copy " +
                                 in.at("k").dump() + " of entity " +
                                 in.at("source").dump() + " is listed twice");
    op.instances.push_back({in.at("source").get<uint32_t>(),
                            in.at("k").get<int>(),
                            in.at("gen").get<uint32_t>()});
  }
  // What the writer writes only beside something else, and the instances
  // the op's own count makes: a file that disagrees with itself lost one
  // half, and the regeneration would delete the copies past the count with
  // no word (sketch::DerivedOp, SketchFeature::RegenerateDerived).
  if (j.contains("source_sketch_id") && op.sourceSketchId == 0)
    throw std::runtime_error("sketch derived op: source_sketch_id 0 names "
                             "no sketch");
  if (j.contains("center_which") && !j.contains("center_entity"))
    throw std::runtime_error("sketch derived op: center_which without "
                             "center_entity");
  if (j.contains("vec2") != j.contains("count2") ||
      (j.contains("count2") && op.count2 < 2 && !op.count2.Bound()))
    throw std::runtime_error("sketch derived op: a grid's vec2 and count2 "
                             "(above 1) come together");
  // A bound count that came out below 1 is the sketch's error when it
  // regenerates, as a file with a text that does not parse is
  // (ExprValue.h, ReadExpr): the file still opens.
  if ((op.count < 1 && !op.count.Bound()) ||
      (op.count2 < 1 && !op.count2.Bound()))
    throw std::runtime_error("sketch derived op: count " +
                             std::to_string(op.count) + " is not a count");
  if (!(op.kind == sketch::DerivedKind::LinkedCopy && op.sourceSketchId != 0)) {
    const int total = op.kind == sketch::DerivedKind::LinearPattern
                          ? op.count.value * op.count2.value
                      : op.kind == sketch::DerivedKind::Mirror ? 2
                                                               : op.count.value;
    for (const auto& in : op.instances)
      if (in.k < 1 || in.k >= total ||
          std::find(op.sourceIds.begin(), op.sourceIds.end(), in.sourceId) ==
              op.sourceIds.end())
        throw std::runtime_error("sketch derived op: instance " +
                                 std::to_string(in.genId) + " (copy " +
                                 std::to_string(in.k) + " of entity " +
                                 std::to_string(in.sourceId) +
                                 ") is not one its count and sources make");
  }
  return op;
}

const char* ExtrudeModeToString(ExtrudeMode mode) {
  switch (mode) {
  case ExtrudeMode::NewBody:
    return "new_body";
  case ExtrudeMode::Add:
    return "add";
  case ExtrudeMode::Cut:
    return "cut";
  }
  return "new_body";
}

ExtrudeMode ExtrudeModeFromString(const std::string& s) {
  if (s == "new_body")
    return ExtrudeMode::NewBody;
  if (s == "add")
    return ExtrudeMode::Add;
  if (s == "cut")
    return ExtrudeMode::Cut;
  throw std::runtime_error("Unknown extrude mode: " + s);
}

const char* BooleanOpToString(BooleanOp op) {
  switch (op) {
  case BooleanOp::Union:
    return "union";
  case BooleanOp::Subtract:
    return "subtract";
  case BooleanOp::Intersect:
    return "intersect";
  }
  return "union";
}

BooleanOp BooleanOpFromString(const std::string& s) {
  if (s == "union")
    return BooleanOp::Union;
  if (s == "subtract")
    return BooleanOp::Subtract;
  if (s == "intersect")
    return BooleanOp::Intersect;
  throw std::runtime_error("Unknown boolean op: " + s);
}

const char* PatternKindToString(PatternKind kind) {
  switch (kind) {
  case PatternKind::Mirror:
    return "mirror";
  case PatternKind::Linear:
    return "linear";
  case PatternKind::Circular:
    return "circular";
  }
  return "linear";
}

PatternKind PatternKindFromString(const std::string& s) {
  if (s == "mirror")
    return PatternKind::Mirror;
  if (s == "linear")
    return PatternKind::Linear;
  if (s == "circular")
    return PatternKind::Circular;
  throw std::runtime_error("unknown pattern kind: " + s +
                           "; kinds: linear, circular, mirror");
}

const char* DatumPlaneKindToString(DatumPlaneKind kind) {
  switch (kind) {
  case DatumPlaneKind::Offset:
    return "offset";
  case DatumPlaneKind::Angled:
    return "angled";
  case DatumPlaneKind::ThroughPoints:
    return "through_points";
  case DatumPlaneKind::FromFit:
    return "from_fit";
  }
  return "offset";
}

DatumPlaneKind DatumPlaneKindFromString(const std::string& s) {
  if (s == "offset")
    return DatumPlaneKind::Offset;
  if (s == "angled")
    return DatumPlaneKind::Angled;
  if (s == "through_points")
    return DatumPlaneKind::ThroughPoints;
  if (s == "from_fit") // v215
    return DatumPlaneKind::FromFit;
  throw std::runtime_error("unknown datum plane kind: " + s +
                           "; kinds: offset, angled, through_points, from_fit");
}

// v215: a datum fitted to a body's triangles
// (docs/modeling/README.md#datums-on-a-scan), as {body_id, point_mm, kind,
// tolerance_mm?}; v230: clip_sigma? and the hints (side?, radius_mm?,
// axis? + axis_tolerance_deg?, within?), each written only when given.
// `kinds` is what this datum accepts; anything else -- auto among them,
// which would let a re-scan change what the datum is -- is refused naming
// them, as is a hint the kind cannot take.
json FitRefToJson(const meshfit::FitRef& f) {
  json j{{"body_id", f.bodyFeatureId},
         {"point_mm", Vec3ToJson(f.pointMm)},
         {"kind", mesh::KindName(f.kind)}};
  if (f.toleranceMm)
    j["tolerance_mm"] = *f.toleranceMm;
  if (f.clipSigma)
    j["clip_sigma"] = meshfit::ClipSigmaJson(*f.clipSigma);
  meshfit::HintsToJson(f.hints, j);
  return j;
}

meshfit::FitRef FitRefFromJson(const json& j, const char* what,
                               std::initializer_list<mesh::Kind> kinds) {
  std::vector<std::string_view> keys{"body_id", "point_mm", "kind",
                                     "tolerance_mm", "clip_sigma"};
  for (const std::string& k : meshfit::HintKeys())
    keys.push_back(k);
  readctx::RefuseUnknownKeys(j, keys, what);
  meshfit::FitRef f;
  f.bodyFeatureId = IdField(j, "body_id", true);
  if (f.bodyFeatureId == 0)
    throw std::runtime_error(std::string(what) +
                             ": body_id is the id of the feature whose body "
                             "it fits");
  f.pointMm = Vec3FromJson(j.at("point_mm"));
  std::string accepted;
  for (mesh::Kind k : kinds)
    accepted += std::string(accepted.empty() ? "" : ", ") + mesh::KindName(k);
  const json& kj = j.at("kind");
  const std::string name = kj.is_string() ? kj.get<std::string>() : kj.dump();
  bool found = false;
  for (mesh::Kind k : kinds)
    if (name == mesh::KindName(k)) {
      f.kind = k;
      found = true;
    }
  if (!found)
    throw std::runtime_error(std::string(what) + ": kind " + name +
                             " is not one it fits (accepted: " + accepted +
                             "; a datum keeps the kind it was fitted as, "
                             "so `auto` is fit_primitive's alone)");
  if (j.contains("tolerance_mm")) {
    const json& t = j.at("tolerance_mm");
    if (!t.is_number() || !std::isfinite(t.get<double>()) ||
        !(t.get<double>() > 0.0))
      throw std::runtime_error(std::string(what) +
                               ": tolerance_mm is a number of mm greater "
                               "than 0 (leave it out for the scan's noise)");
    f.toleranceMm = t.get<double>();
  }
  if (j.contains("clip_sigma")) {
    int k = 0;
    if (!meshfit::ClipSigmaFromJson(j.at("clip_sigma"), k))
      throw std::runtime_error(std::string(what) + ": clip_sigma: unknown " +
                               j.at("clip_sigma").dump() +
                               ". Accepted: " + meshfit::AcceptedClipSigma());
    f.clipSigma = k;
  }
  f.hints = meshfit::HintsFromJson(j, what);
  if (const char* h = f.hints.NotFor(f.kind))
    throw std::runtime_error(std::string(what) + ": " + h +
                             " does not apply to a " + mesh::KindName(f.kind));
  return f;
}

const char* FrameKindToString(FrameKind kind) {
  switch (kind) {
  case FrameKind::Explicit:
    return "explicit";
  case FrameKind::FromElement:
    return "from_element";
  case FrameKind::Offset:
    return "offset";
  case FrameKind::Through:
    return "through";
  }
  return "explicit";
}

FrameKind FrameKindFromString(const std::string& s) {
  if (s == "explicit")
    return FrameKind::Explicit;
  if (s == "from_element")
    return FrameKind::FromElement;
  if (s == "offset")
    return FrameKind::Offset;
  if (s == "through") // v272
    return FrameKind::Through;
  throw std::runtime_error("unknown Frame kind '" + s +
                           "' (expected one of: explicit, from_element, "
                           "offset, through)");
}

// A datum's point (v272; docs/modeling/README.md#datums-on-datums):
// [x, y, z], or {frame: id}, a Frame of the part whose origin it is.
json DatumPointJson(uint64_t frameId, const glm::dvec3& at) {
  if (frameId != 0)
    return {{"frame", frameId}};
  return Vec3ToJson(at);
}

void ReadDatumPoint(const json& j, const std::string& what, uint64_t& frameId,
                    glm::dvec3& at) {
  frameId = 0;
  if (!j.is_object()) {
    at = Vec3FromJson(j);
    return;
  }
  readctx::RefuseUnknownKeys(j, {"frame"}, what);
  if (!j.contains("frame"))
    throw std::runtime_error(what + " is [x, y, z] or {frame: id}, not " +
                             j.dump());
  if (j.at("frame").is_string())
    throw std::runtime_error(what + " frame '" +
                             j.at("frame").get<std::string>() +
                             "' is a name; a document stores the frame's id");
  frameId = IdField(j, "frame", true);
  if (frameId == 0)
    throw std::runtime_error(what + " frame 0 is no frame");
}

// The expression texts of points some of which stand on a Frame: those have
// none, so a text there is refused rather than dropped by the next save.
void RefuseFramePointExprs(const std::vector<uint64_t>& frames,
                           const std::vector<Vec3Exprs>& texts,
                           const std::string& what) {
  for (size_t i = 0; i < frames.size() && i < texts.size(); i++)
    if (frames[i] != 0 && AnyBound(texts[i]))
      throw std::runtime_error(what + " " + std::to_string(i) +
                               " stands on a frame and takes no expression "
                               "(\"\" for each coordinate)");
}

// Texts as written: none for a point on a Frame.
std::vector<Vec3Exprs> TextsOffFrames(std::vector<Vec3Exprs> texts,
                                      const std::vector<uint64_t>& frames) {
  for (size_t i = 0; i < frames.size() && i < texts.size(); i++)
    if (frames[i] != 0)
      texts[i] = {};
  return texts;
}

const char* DatumAxisKindToString(DatumAxisKind kind) {
  switch (kind) {
  case DatumAxisKind::TwoPoints:
    return "two_points";
  case DatumAxisKind::SketchLine:
    return "sketch_line";
  case DatumAxisKind::GlobalX:
    return "global_x";
  case DatumAxisKind::GlobalY:
    return "global_y";
  case DatumAxisKind::GlobalZ:
    return "global_z";
  case DatumAxisKind::FromFit:
    return "from_fit";
  }
  return "two_points";
}

DatumAxisKind DatumAxisKindFromString(const std::string& s) {
  if (s == "two_points")
    return DatumAxisKind::TwoPoints;
  if (s == "sketch_line")
    return DatumAxisKind::SketchLine;
  if (s == "global_x")
    return DatumAxisKind::GlobalX;
  if (s == "global_y")
    return DatumAxisKind::GlobalY;
  if (s == "global_z")
    return DatumAxisKind::GlobalZ;
  if (s == "from_fit") // v215
    return DatumAxisKind::FromFit;
  throw std::runtime_error("unknown datum axis kind: " + s +
                           "; kinds: two_points, sketch_line, global_x, "
                           "global_y, global_z, from_fit");
}

const char* Curve3DKindToString(Curve3DKind kind) {
  return Curve3DKindName(kind); // core/features/CurveFeature.h
}

Curve3DKind Curve3DKindFromString(const std::string& s) {
  if (s == "fit_spline")
    return Curve3DKind::FitSpline;
  if (s == "helix")
    return Curve3DKind::Helix;
  if (s == "control_poly")
    return Curve3DKind::ControlPoly;
  if (s == "bent_path")
    return Curve3DKind::BentPath;
  if (s == "hermite")
    return Curve3DKind::Hermite; // v261
  throw std::runtime_error("Unknown curve3d kind: " + s);
}

const char* PlaneTypeToString(PlaneType type) {
  switch (type) {
  case PlaneType::XY:
    return "xy";
  case PlaneType::XZ:
    return "xz";
  case PlaneType::YZ:
    return "yz";
  }
  return "xy";
}

PlaneType PlaneTypeFromString(const std::string& s) {
  if (s == "xy")
    return PlaneType::XY;
  if (s == "xz")
    return PlaneType::XZ;
  if (s == "yz")
    return PlaneType::YZ;
  throw std::runtime_error("Unknown base plane: " + s);
}

// A direct edit's face refs (docs/modeling/README.md#direct-edit): each
// {feature_id, element} with the fingerprint of the face as it was picked,
// when the name is an index into a file (v192).
json DirectFaceToJson(const ElementRef& ref,
                      const directedit::Fingerprints& prints) {
  json f = PickedRefJson(ref);
  if (const auto it = prints.find(ref.name); it != prints.end())
    f["fingerprint"] = {{"surface", it->second.surface},
                        {"area_mm2", it->second.areaMm2},
                        {"centroid_mm",
                         {it->second.centroid.x, it->second.centroid.y,
                          it->second.centroid.z}}};
  return f;
}

// The writer writes both halves of the ref, so either missing -- or a key
// it never writes -- is damage: read as a default, it named some other face
// and the next save dropped what the file held.
ElementRef DirectFaceFromJson(const json& f, directedit::Fingerprints& prints) {
  readctx::RefuseUnknownKeys(f,
                             {"feature_id", "element", "fingerprint", "pieces"},
                             "direct-edit face");
  const json& element = f.at("element");
  if (!element.is_string())
    throw std::runtime_error("a face's element is a name, got " +
                             element.dump().substr(0, 80));
  ElementRef ref{IdField(f, "feature_id", true), element.get<std::string>(),
                 ReadPieces(f, "direct-edit face")};
  if (f.contains("fingerprint")) {
    const json& p = f.at("fingerprint");
    readctx::RefuseUnknownKeys(p, {"surface", "area_mm2", "centroid_mm"},
                               "face fingerprint");
    directedit::FaceFingerprint print;
    print.surface = p.at("surface").get<std::string>();
    print.areaMm2 = p.at("area_mm2").get<double>();
    if (!HasArrayOf(p, "centroid_mm", 3))
      throw std::runtime_error("a face fingerprint has no centroid_mm");
    const json& c = p.at("centroid_mm");
    print.centroid = {c[0].get<double>(), c[1].get<double>(),
                      c[2].get<double>()};
    prints[ref.name] = print;
  }
  return ref;
}

json DirectFacesToJson(const std::vector<ElementRef>& faces,
                       const directedit::Fingerprints& prints) {
  json arr = json::array();
  for (const ElementRef& ref : faces)
    arr.push_back(DirectFaceToJson(ref, prints));
  return arr;
}

std::vector<ElementRef> DirectFacesFromJson(const json& arr,
                                            directedit::Fingerprints& prints) {
  if (!arr.is_array())
    throw std::runtime_error("faces is a list of {feature_id, element}");
  std::vector<ElementRef> out;
  for (const json& f : arr)
    out.push_back(DirectFaceFromJson(f, prints));
  return out;
}

json AxisRefToJson(const AxisRef& axis) {
  switch (axis.kind) {
  case AxisRef::Kind::X:
    return {{"kind", "x"}};
  case AxisRef::Kind::Y:
    return {{"kind", "y"}};
  case AxisRef::Kind::Z:
    return {{"kind", "z"}};
  case AxisRef::Kind::SketchLine:
    return {{"kind", "sketch_line"},
            {"sketch_id", axis.sketchId},
            {"entity_id", axis.entityId}};
  case AxisRef::Kind::DatumAxis:
    return {{"kind", "datum_axis"}, {"datum_axis_id", axis.datumAxisId}};
  case AxisRef::Kind::Custom: {
    json j = {
        {"kind", "custom"},
        {"origin", {axis.origin.x, axis.origin.y, axis.origin.z}},
        {"direction", {axis.direction.x, axis.direction.y, axis.direction.z}}};
    WriteVec3Exprs(j, "origin", axis.originExpr);
    return j;
  }
  }
  return {{"kind", "x"}};
}

AxisRef AxisRefFromJson(const json& j) {
  AxisRef axis;
  const std::string kind = j.at("kind").get<std::string>();
  if (kind == "sketch_line")
    readctx::RefuseUnknownKeys(j, {"kind", "sketch_id", "entity_id"}, "axis");
  else if (kind == "datum_axis")
    readctx::RefuseUnknownKeys(j, {"kind", "datum_axis_id"}, "axis");
  else if (kind == "custom")
    readctx::RefuseUnknownKeys(
        j, {"kind", "origin", "origin_expr", "direction"}, "axis");
  else
    readctx::RefuseUnknownKeys(j, {"kind"}, "axis");
  if (kind == "x")
    axis.kind = AxisRef::Kind::X;
  else if (kind == "y")
    axis.kind = AxisRef::Kind::Y;
  else if (kind == "z")
    axis.kind = AxisRef::Kind::Z;
  else if (kind == "sketch_line") {
    axis.kind = AxisRef::Kind::SketchLine;
    axis.sketchId = IdField(j, "sketch_id", true);
    axis.entityId = EntityIdFromJson(j.at("entity_id"), "axis entity_id");
  } else if (kind == "datum_axis") {
    axis.kind = AxisRef::Kind::DatumAxis;
    axis.datumAxisId = IdField(j, "datum_axis_id", true);
  } else if (kind == "custom") {
    // A point and a direction, both written out: [x, y, z] in mm.
    axis.kind = AxisRef::Kind::Custom;
    const auto triple = [&](const char* key) {
      const json& v = j.at(key);
      if (!v.is_array() || v.size() != 3)
        throw std::runtime_error(std::string("a custom axis's ") + key +
                                 " is [x, y, z]");
      return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    axis.origin = triple("origin");
    axis.originExpr = ReadVec3Exprs(j, "origin");
    axis.direction = triple("direction");
    if (glm::dot(axis.direction, axis.direction) < 1e-18)
      throw std::runtime_error("a custom axis's direction is zero; give the "
                               "way the axis points, e.g. [0, 0, 1]");
  } else {
    throw std::runtime_error("Unknown axis kind \"" + kind +
                             "\": x, y, z, sketch_line {sketch_id, "
                             "entity_id}, datum_axis {datum_axis_id} or "
                             "custom {origin, direction}");
  }
  return axis;
}

} // namespace

json MigratedFeatureJson(json j, int version) {
  // An Import before v190 had no up axis: it stood as the file was. The
  // default is now `auto`, which would turn a saved SolidWorks part on
  // reload — so an older one says `none`, and no saved part moves.
  if (version < 190 && j.is_object() &&
      j.value("type", std::string{}) == "Import" && !j.contains("up_axis"))
    j["up_axis"] = "none";
  return j;
}

namespace DocumentIO {

json ElementMapToJson(const ElementMap& map) {
  json faces = json::object();
  for (const auto& [index, name] : map.names)
    faces[std::to_string(index)] = name;
  json edges = json::object();
  for (const auto& [index, name] : map.edgeNames)
    edges[std::to_string(index)] = name;
  return json{{"faces", std::move(faces)}, {"edges", std::move(edges)}};
}

ElementMap ElementMapFromJson(const json& j) {
  readctx::RefuseUnknownKeys(j, {"faces", "edges"}, "element map");
  ElementMap map;
  const json faces = j.value("faces", json::object());
  const json edges = j.value("edges", json::object());
  for (const auto& [key, value] : faces.items())
    map.names[std::stoi(key)] = value.get<std::string>();
  for (const auto& [key, value] : edges.items())
    map.edgeNames[std::stoi(key)] = value.get<std::string>();
  return map;
}

namespace {
// An Appearance's set fields (v54); the face form (v164) adds `element`.
json AppearanceToJson(const Appearance& ap) {
  json a = json::object();
  if (ap.color)
    a["color"] = {ap.color->x, ap.color->y, ap.color->z};
  if (ap.roughness)
    a["roughness"] = *ap.roughness;
  if (ap.metallic)
    a["metallic"] = *ap.metallic;
  if (ap.anisotropy)
    a["anisotropy"] = *ap.anisotropy;
  if (ap.brush)
    a["brush"] = CADMaterials::BrushModeName(*ap.brush);
  if (ap.brushAxis)
    a["brush_axis"] = {ap.brushAxis->x, ap.brushAxis->y, ap.brushAxis->z};
  if (ap.clearcoat)
    a["clearcoat"] = *ap.clearcoat;
  if (ap.clearcoatRoughness)
    a["clearcoat_roughness"] = *ap.clearcoatRoughness;
  if (ap.painted) // v312; omit when not
    a["painted"] = true;
  return a;
}
Appearance AppearanceFromJson(const json& a) {
  Appearance ap;
  if (HasArrayOf(a, "color", 3)) {
    const json& c = a.at("color");
    ap.color = glm::vec3(c.at(0).get<float>(), c.at(1).get<float>(),
                         c.at(2).get<float>());
  }
  if (a.contains("roughness"))
    ap.roughness = a.at("roughness").get<float>();
  if (a.contains("metallic"))
    ap.metallic = a.at("metallic").get<float>();
  // The finish (v311). Out of range is refused, as set_appearance refuses
  // it: a coat of 1.5 would give back more light than it gets.
  const auto unit = [&](const char* key) -> std::optional<float> {
    if (!a.contains(key))
      return std::nullopt;
    const double v = a.at(key).get<double>();
    if (!(v >= 0.0 && v <= 1.0))
      throw std::runtime_error(std::string("appearance ") + key +
                               " is a fraction, 0 to 1; got " +
                               a.at(key).dump());
    return static_cast<float>(v);
  };
  ap.anisotropy = unit("anisotropy");
  ap.clearcoat = unit("clearcoat");
  ap.clearcoatRoughness = unit("clearcoat_roughness");
  if (a.contains("brush"))
    ap.brush =
        CADMaterials::BrushModeFromString(a.at("brush").get<std::string>());
  if (HasArrayOf(a, "brush_axis", 3)) {
    const json& v = a.at("brush_axis");
    const glm::dvec3 axis(v.at(0).get<double>(), v.at(1).get<double>(),
                          v.at(2).get<double>());
    if (!(glm::length(axis) > 1e-9))
      throw std::runtime_error("appearance brush_axis is a direction in the "
                               "body's own frame; got " +
                               v.dump());
    // A unit axis is kept as it is: normalizing one again can move its last
    // bit, and a file opened and saved unchanged then differed from itself.
    ap.brushAxis = std::abs(glm::length(axis) - 1.0) <= 1e-12
                       ? axis
                       : glm::normalize(axis);
  }
  ap.painted = a.value("painted", false); // absent (pre-v312) = not
  if (ap.painted && !ap.color)
    throw std::runtime_error("appearance painted needs a color: the paint's");
  return ap;
}
// The keys AppearanceFromJson reads; a face's entry adds `element`.
constexpr const char* kLookKeys =
    "color, roughness, metallic, anisotropy, brush, brush_axis, clearcoat, "
    "clearcoat_roughness, painted";
} // namespace

namespace {
// v240: {density_kg_m3} or {mass_g} (docs/inspect/README.md
// #mass-overrides); absent = the material's density.
json MassOverrideToJson(const MassOverride& o) {
  json j = json::object();
  if (o.densityKgM3)
    j["density_kg_m3"] = *o.densityKgM3;
  if (o.massG)
    j["mass_g"] = *o.massG;
  if (o.basis != MassBasis::Unset) // v280
    j["basis"] = MassBasisName(o.basis);
  if (!o.note.empty())
    j["note"] = o.note;
  return j;
}

// Refuses an unknown key, both forms, and a value that is not positive.
MassOverride MassOverrideFromJson(const json& j, std::string_view what) {
  readctx::RefuseUnknownKeys(j, {"density_kg_m3", "mass_g", "basis", "note"},
                             what);
  MassOverride o;
  if (j.contains("density_kg_m3"))
    o.densityKgM3 = j.at("density_kg_m3").get<double>();
  if (j.contains("mass_g"))
    o.massG = j.at("mass_g").get<double>();
  if (j.contains("basis")) { // v280
    const std::string b = j.at("basis").get<std::string>();
    if (!MassBasisFromString(b, o.basis))
      throw std::runtime_error(std::string(what) + ": basis '" + b +
                               "' is not one of: " + MassBasisList());
  }
  if (j.contains("note"))
    o.note = j.at("note").get<std::string>();
  if (!o.Any())
    throw std::runtime_error(std::string(what) +
                             " sets neither density_kg_m3 nor mass_g");
  if (std::string why = MassOverrideRefusal(o); !why.empty())
    throw std::runtime_error(std::string(what) + ": " + why);
  return o;
}
} // namespace

json FeatureToJson(const Feature& feature) {
  json j;
  j["type"] = feature.TypeName();
  j["name"] = feature.GetName();
  if (feature.GetId() != 0) {
    j["id"] = feature.GetId();
  }
  if (!feature.GetMaterial().empty()) { // omit default to keep JSON compact
    j["material"] = feature.GetMaterial();
  }
  if (feature.GetMassOverride().Any()) // v240; omit when the material's
    j["mass_override"] = MassOverrideToJson(feature.GetMassOverride());
  if (feature.GetAppearance().Any()) // v54; omit when pure material
    j["appearance"] = AppearanceToJson(feature.GetAppearance());
  if (!feature.GetFaceAppearances().empty()) { // v164; omit when none
    json faces = json::array();
    for (const FaceAppearance& fa : feature.GetFaceAppearances()) {
      json a = AppearanceToJson(fa.look);
      a["element"] = fa.element;
      faces.push_back(std::move(a));
    }
    j["face_appearance"] = std::move(faces);
  }
  if (feature.IsSuppressed()) { // v19; omit when active
    j["suppressed"] = true;
  }

  if (auto* sk = dynamic_cast<const SketchFeature*>(&feature)) {
    j["plane"] = {{"origin", Vec3ToJson(sk->plane.GetOrigin())},
                  {"normal", Vec3ToJson(sk->plane.GetNormal())},
                  {"uAxis", Vec3ToJson(sk->plane.GetUAxis())}};
    if (sk->planeRef != 0) { // v12: tracked datum plane (omit when baked)
      j["plane_ref"] = sk->planeRef;
    }
    if (sk->planeRefSketch != 0) // v193: which sketch of a Derived's copies
      j["plane_ref_sketch"] = sk->planeRefSketch;
    if (sk->faceRef.IsSet()) { // v16: attached body face (toponaming)
      j["face_ref"] = {{"feature_id", sk->faceRef.featureId},
                       {"element", sk->faceRef.name}};
    }
    j["entities"] = json::array();
    for (const auto& entity : sk->entities) {
      json ej = EntityToJson(entity);
      // v305: a piece a split added names the entity it was cut from.
      if (const uint32_t from = sk->SplitOrigin(sketch::EntityId(entity));
          from != 0)
        ej["from"] = from;
      // v38: expression-driven coordinate fields ride on the entity as
      // "<field>_expr" keys (omitted when absent, like constraint "expr").
      const auto it = sk->entityExprs.find(sketch::EntityId(entity));
      if (it != sk->entityExprs.end()) {
        for (const auto& [field, expr] : it->second) {
          if (!expr.empty())
            ej[field + "_expr"] = expr;
        }
      }
      j["entities"].push_back(std::move(ej));
    }
    j["constraints"] = json::array();
    for (const auto& c : sk->constraints) {
      if (!c.driven) {
        j["constraints"].push_back(ConstraintToJson(c));
        continue;
      }
      // A driven dimension's value is what the geometry measures, read here
      // rather than kept beside it, so it cannot go stale.
      sketch::Constraint measured = c;
      measured.value =
          sketch::MeasureDimension(sk->entities, c).value_or(c.value);
      j["constraints"].push_back(ConstraintToJson(measured));
    }
    if (!sk->derived.empty()) { // omit when empty to keep JSON compact
      j["derived_ops"] = json::array();
      for (const auto& op : sk->derived)
        j["derived_ops"].push_back(DerivedOpToJson(op));
    }
    if (!sk->external.empty()) { // v48: live projected geometry
      j["external"] = json::array();
      for (const auto& e : sk->external) {
        if (e.kind == sketch::ExternalKind::Section) { // v214
          json ej = {{"kind", "section"},
                     {"fit", sketch::ToString(e.fit)},
                     {"gen_ids", e.genIds}};
          if (!e.sectionBodies.empty())
            ej["bodies"] = e.sectionBodies;
          if (e.toleranceMm > 0.0)
            ej["tolerance_mm"] = e.toleranceMm;
          if (e.fit == sketch::SectionFit::Pieces) // v234
            ej["detail"] = e.detail;
          j["external"].push_back(std::move(ej));
          continue;
        }
        json ej = {
            {"feature_id", e.ref.featureId},
            {"element", e.ref.name},
            {"kind", e.kind == sketch::ExternalKind::Edge ? "edge" : "face"}};
        ej["gen_ids"] = e.genIds;
        // v195: an imported element as it was projected. A print taken for
        // another name is stale (a re-pick the next regeneration has not
        // seen yet replaces it), and the reader refuses one that disagrees
        // with its reference, so it is not written.
        if (e.print && e.print->element == e.ref.name) {
          const bool face = e.kind == sketch::ExternalKind::Face;
          ej["fingerprint"] = {{"element", e.print->element},
                               {"shape", e.print->shape},
                               {face ? "area_mm2" : "length_mm", e.print->size},
                               {"centroid_mm",
                                {e.print->centroid.x, e.print->centroid.y,
                                 e.print->centroid.z}}};
        }
        j["external"].push_back(std::move(ej));
      }
    }
    if (!sk->images
             .empty()) { // v49: reference underlays (bytes stored out-of-band)
      j["images"] = json::array();
      for (const auto& img : sk->images) {
        json ij = {{"id", img.id},
                   {"asset", img.asset},
                   {"origin", Vec2ToJson(img.origin)},
                   {"rotation", img.rotation},
                   {"units_per_pixel", img.unitsPerPixel},
                   {"opacity", img.opacity},
                   {"width_px", img.widthPx},
                   {"height_px", img.heightPx}};
        if (img.hidden)
          ij["hidden"] = true; // omit when visible to keep JSON compact
        if (img.showAlways)
          ij["show_always"] = true; // v166, omitted when off
        j["images"].push_back(std::move(ij));
      }
      j["next_image_id"] = sk->nextImageId;
    }
    // v234: entities traced over a section, and where from. A record of a
    // gone entity or section is not written.
    json traced = json::array();
    for (const sketch::TracedFrom& t : sk->traced)
      if (sk->IndexOfEntity(t.entity) != std::numeric_limits<size_t>::max() &&
          t.section < sk->external.size() &&
          sk->external[t.section].kind == sketch::ExternalKind::Section)
        traced.push_back({{"entity", t.entity},
                          {"section", t.section},
                          {"chain", t.chain},
                          {"from", t.from},
                          {"to", t.to}});
    if (!traced.empty())
      j["traced"] = std::move(traced);
  } else if (auto* ext = dynamic_cast<const ExtrudeFeature*>(&feature)) {
    j["sketch_id"] = ext->sketchId;
    WriteExpr(j, "distance",
              ext->distance); // literals stay plain numbers (v11)
    j["reversed"] = ext->reversed;
    j["mode"] = ExtrudeModeToString(ext->mode);
    if (ext->endMode != ExtrudeEnd::Blind) { // v18; omit the default
      // through_all v52, through_all_both v302
      j["end_mode"] = ExtrudeEndName(ext->endMode);
      if (ext->endMode == ExtrudeEnd::TwoSided) {
        WriteExpr(j, "distance2", ext->distance2);
      }
      if (ext->endMode == ExtrudeEnd::UpToFace) {
        j["end_target"] = {{"feature_id", ext->endTarget.featureId},
                           {"element", ext->endTarget.name}};
      }
    }
    if (!ext->regions.empty()) // v34; omit = whole sketch
      j["regions"] = ext->regions;
    if (!ext->cutBodies.empty()) // v304; omit = every body
      j["bodies"] = ext->cutBodies;
    // v168: a twist, omitted when there is none, so an untwisted extrude
    // writes what it always did.
    if (ext->twistDeg != 0.0 || !ext->twistDeg.expr.empty())
      j["twist_deg"] = ext->twistDeg.value;
    WriteExprText(j, "twist", ext->twistDeg.expr);
    if (ext->herringbone)
      j["herringbone"] = true;
    // v183: a taper, omitted when there is none.
    if (ext->taperDeg != 0.0 || !ext->taperDeg.expr.empty())
      j["taper_deg"] = ext->taperDeg.value;
    WriteExprText(j, "taper", ext->taperDeg.expr);
    if (ext->thin) { // v18; omit when off
      json thin = {{"thickness", ext->thinThickness.value},
                   {"side", ext->thinSide == sketch::ThinSide::Out  ? "out"
                            : ext->thinSide == sketch::ThinSide::In ? "in"
                                                                    : "both"}};
      WriteExprText(thin, "thickness", ext->thinThickness.expr);
      j["thin"] = thin;
    }
  } else if (auto* box = dynamic_cast<const BoxFeature*>(&feature)) {
    j["position"] = Vec3ToJson(box->position);
    WriteVec3Exprs(j, "position", box->positionExpr); // v222
    j["width"] = box->width.value;
    j["height"] = box->height.value;
    j["depth"] = box->depth.value;
    // v61: the primitives became expression-driven. "<field>_expr" is the
    // format's standing convention and is omitted when the field is a plain
    // literal, so a file that uses none of them is byte-identical to v60.
    WriteExprText(j, "width", box->width.expr);
    WriteExprText(j, "height", box->height.expr);
    WriteExprText(j, "depth", box->depth.expr);
  } else if (auto* sphere = dynamic_cast<const SphereFeature*>(&feature)) {
    j["center"] = Vec3ToJson(sphere->center);
    WriteVec3Exprs(j, "center", sphere->centerExpr); // v222
    WriteExpr(j, "radius", sphere->radius);
  } else if (auto* cyl = dynamic_cast<const CylinderFeature*>(&feature)) {
    j["center"] = Vec3ToJson(cyl->center);
    WriteVec3Exprs(j, "center", cyl->centerExpr); // v222
    j["direction"] = Vec3ToJson(cyl->direction);
    j["radius"] = cyl->radius.value;
    j["height"] = cyl->height.value;
    WriteExprText(j, "radius", cyl->radius.expr);
    WriteExprText(j, "height", cyl->height.expr);
  } else if (auto* fastener = dynamic_cast<const FastenerFeature*>(&feature)) {
    j["standard"] = fastener->standard;
    j["size"] = fastener->size;
    if (fastener->length > 0.0)
      j["length"] = fastener->length.value; // a nut and a washer have none
    WriteExprText(j, "length", fastener->length.expr);
    // Omitted when empty, which means "the drive this standard is made with"
    // — the default, and the only value that stays right if the standard's
    // recess is ever corrected.
    if (!fastener->drive.empty())
      j["drive"] = fastener->drive;
    // v281: the property class, written only when there is one
    // (docs/parts/README.md#what-a-bolt-carries).
    if (!fastener->propertyClass.empty())
      j["property_class"] = fastener->propertyClass;
  } else if (auto* bearing = dynamic_cast<const BearingFeature*>(&feature)) {
    j["designation"] = bearing->designation; // v141
  } else if (auto* ge =
                 dynamic_cast<const SphericalBearingFeature*>(&feature)) {
    j["designation"] = ge->designation; // v245
  } else if (auto* rod = dynamic_cast<const RodEndFeature*>(&feature)) {
    j["designation"] = rod->designation; // v245
  } else if (auto* ball =
                 dynamic_cast<const SphericalInnerRingFeature*>(&feature)) {
    j["designation"] = ball->designation; // v245
  } else if (auto* clamp = dynamic_cast<const HoseClampFeature*>(&feature)) {
    j["size"] = clamp->size; // v288
    WriteExpr(j, "clamp_d_mm", clamp->clampDMm);
  } else if (auto* ring = dynamic_cast<const RetainingRingFeature*>(&feature)) {
    j["standard"] = ring->standard; // v156
    WriteExpr(j, "size", ring->size);
  } else if (auto* groove =
                 dynamic_cast<const RetainingRingGrooveFeature*>(&feature)) {
    j["face"] = {{"feature_id", groove->face.featureId}, // v156
                 {"element", groove->face.name}};
    j["from"] = {{"feature_id", groove->from.featureId},
                 {"element", groove->from.name}};
    WriteExpr(j, "offset", groove->offset);
    if (!groove->standard.empty())
      j["standard"] = groove->standard;
  } else if (auto* hook = dynamic_cast<const SnapHookFeature*>(&feature)) {
    j["face"] = {{"feature_id", hook->face.featureId}, // v238
                 {"element", hook->face.name}};
    if (hook->at)
      j["at_mm"] = {hook->at->x, hook->at->y, hook->at->z};
    j["toward"] = {hook->toward.x, hook->toward.y, hook->toward.z};
    // A size is written when it is given: 0 is "derive it", and absent.
    // Anything else is written, a negative one too, which is refused when
    // it is built and must not hide from the hash until then.
    for (const auto& [key, v] : SnapHookSizes(*hook))
      if (v->value != 0.0 || !v->expr.empty())
        WriteExpr(j, key, *v);
  } else if (auto* import = dynamic_cast<const ImportFeature*>(&feature)) {
    j["path"] = import->path;
    if (import->keepOrigin) // v97; absent = centred, as every older file was
      j["keep_origin"] = true;
    if (import->lengthUnit != units::Length::Millimetre) // v103; absent = mm
      j["units"] = units::ToString(import->lengthUnit);
    if (import->hasColor) // only when set: pre-I2 files stay byte-identical
      j["color"] = Vec3ToJson(import->color);
    // v190; absent = auto (a file older than v190 is migrated to none)
    if (import->upAxis != interchange::UpAxis::Auto)
      j["up_axis"] = interchange::ToString(import->upAxis);
    if (import->turnDeg != 0.0 || !import->turnExpr.empty()) // v190
      j["turn_deg"] = import->turnDeg;
    WriteExprText(j, "turn_deg", import->turnExpr); // v224
    // v200; absent = facets, how every older mesh import was read
    if (import->representation != mesh::Representation::Facets)
      j["representation"] = mesh::ToString(import->representation);
    if (import->minSides != mesh::kDefaultMinSides) // v200; absent = 12
      j["min_sides"] = import->minSides;
    // v213; absent = where the up axis and the centring put it
    const importplace::Placement& pl = import->placement;
    if (pl.translateMm != glm::dvec3(0.0) || pl.rotateDeg != glm::dvec3(0.0) ||
        AnyBound(import->translateExpr) || AnyBound(import->rotateExpr)) {
      j["placement"] = {{"translate_mm", Vec3ToJson(pl.translateMm)},
                        {"rotate_deg", Vec3ToJson(pl.rotateDeg)}};
      WriteVec3Exprs(j["placement"], "translate_mm", import->translateExpr);
      WriteVec3Exprs(j["placement"], "rotate_deg", import->rotateExpr);
    }
    if (pl.scale != 1.0 || !import->scaleExpr.empty()) // v213; absent = 1
      j["scale"] = pl.scale;
    WriteExprText(j, "scale", import->scaleExpr); // v224
    if (!import->stored.empty()) // v267; absent = the file only
      j["stored"] = import->stored;
    if (import->splitShells) // v267; absent = one body a product
      j["split_shells"] = true;
  } else if (auto* tf = dynamic_cast<const TemplateFeature*>(&feature)) {
    // v161 (docs/modeling/templates.md). The definition rides in full, so
    // the chain hash covers what the instance expands and a part rebuilds
    // from its own file.
    j["template"] = tf->templateName;
    j["revision"] = tf->definition.revision;
    if (const auto on = tf->values.find("on");
        on != tf->values.end() && !on->second.ref.is_null())
      j["on"] = on->second.ref;
    j["parameters"] = tmpl::ValuesToJson(tf->definition, tf->values);
    json ids = json::array();
    for (const auto& [local, id] : tf->ids)
      ids.push_back(json::array({local, id}));
    j["ids"] = std::move(ids);
    if (!tf->definition.features.empty())
      j["definition"] = tmpl::ToJson(tf->definition);
  } else if (auto* d = dynamic_cast<const DerivedFeature*>(&feature)) {
    // v84 (docs/modeling/derived.md). The snapshot rides here in full
    // but for the B-Reps, which are document assets: the chain hash is a
    // hash of this JSON, so an update (new asset names, new element maps,
    // new source hash) invalidates everything after the feature.
    j["source_part"] = d->sourcePart;
    j["source_name"] = d->sourceName;
    if (d->sourceConfiguration != 0) // v133; absent = the source's active one
      j["configuration"] = d->sourceConfiguration;
    if (!d->bodies.empty())
      j["bodies"] = d->bodies;
    if (!d->bodyNames.empty())
      j["body_names"] = d->bodyNames; // v85
    j["placement"] = {{"position", Vec3ToJson(d->position)},
                      {"orientation", QuatToJson(d->orientation)}};
    WriteVec3Exprs(j["placement"], "position", d->positionExpr); // v222
    j["reference"] = d->reference;
    json bodies = json::array();
    for (const DerivedBody& b : d->snapshot) {
      json bj{{"asset", b.asset},
              {"name", b.name},
              {"material", b.material},
              {"source_created_by", b.sourceCreatedBy},
              {"element_map", ElementMapToJson(b.elementMap)}};
      if (b.hasDisplayColor)
        bj["display_color"] = Vec3ToJson(b.displayColor);
      if (b.massOverride.Any()) // v240
        bj["mass_override"] = MassOverrideToJson(b.massOverride);
      // v182: the source's size bands, as it read them.
      if (!b.fitBands.empty()) {
        json bands = json::array();
        for (const FitBand& f : b.fitBands) {
          json fj{{"face", f.face.name},
                  {"lower", f.lower},
                  {"upper", f.upper},
                  {"side", f.side == FitBand::Side::Hole    ? "hole"
                           : f.side == FitBand::Side::Shaft ? "shaft"
                                                            : "either"},
                  {"label", f.label}};
          if (f.allowance != 0.0)
            fj["allowance"] = f.allowance;
          if (f.printedPress)
            fj["printed_press"] = true;
          bands.push_back(std::move(fj));
        }
        bj["fit_bands"] = std::move(bands);
      }
      bodies.push_back(std::move(bj));
    }
    if (!d->sketches.empty()) // v193
      j["sketches"] = d->sketches;
    if (!d->sketchNames.empty()) // v193
      j["sketch_names"] = d->sketchNames;
    if (!d->follow) // v193; absent = follows
      j["follow"] = false;
    json snap = {{"bodies", std::move(bodies)}};
    // v193: the content key of what the snapshot holds, in place of the
    // source's chain hash (a std::hash of its JSON, which moved with the
    // standard library and with every key a build added).
    if (d->sourceKey != 0)
      snap["source_key"] = inputhash::Hex(d->sourceKey);
    if (!d->sketchSnapshot.empty()) {
      json sketches = json::array();
      for (const DerivedSketch& sk : d->sketchSnapshot) {
        json entities = json::array();
        for (const sketch::Entity& e : sk.entities)
          entities.push_back(EntityToJson(e));
        sketches.push_back({{"source_id", sk.sourceSketch},
                            {"name", sk.name},
                            {"plane",
                             {{"origin", Vec3ToJson(sk.plane.GetOrigin())},
                              {"normal", Vec3ToJson(sk.plane.GetNormal())},
                              {"uAxis", Vec3ToJson(sk.plane.GetUAxis())}}},
                            {"entities", std::move(entities)}});
      }
      snap["sketches"] = std::move(sketches);
    }
    j["snapshot"] = std::move(snap);
  } else if (auto* dp = dynamic_cast<const DatumPlaneFeature*>(&feature)) {
    j["kind"] = DatumPlaneKindToString(dp->kind);
    // Parent (Offset/Angled): earlier datum by id, or a base plane.
    if (dp->kind != DatumPlaneKind::ThroughPoints &&
        dp->kind != DatumPlaneKind::FromFit) {
      if (dp->parentId != 0)
        j["parent_id"] = dp->parentId;
      else
        j["base_plane"] = PlaneTypeToString(dp->basePlane);
    }
    // Emit only the active variant's fields.
    switch (dp->kind) {
    case DatumPlaneKind::Offset:
      WriteExpr(j, "offset", dp->offset);
      if (dp->flip)
        j["flip"] = true;
      break;
    case DatumPlaneKind::Angled:
      j["axis"] = AxisRefToJson(dp->axis);
      j["angle_deg"] = dp->angleDeg.value;
      WriteExprText(j, "angle", dp->angleDeg.expr);
      break;
    case DatumPlaneKind::ThroughPoints:
      j["points"] = {DatumPointJson(dp->pFrame[0], dp->p0),
                     DatumPointJson(dp->pFrame[1], dp->p1),
                     DatumPointJson(dp->pFrame[2], dp->p2)};
      WritePointExprs(
          j, "points",
          TextsOffFrames({dp->pExpr[0], dp->pExpr[1], dp->pExpr[2]},
                         {dp->pFrame[0], dp->pFrame[1], dp->pFrame[2]}));
      break;
    case DatumPlaneKind::FromFit:
      j["fit"] = FitRefToJson(dp->fit);
      break;
    }
  } else if (auto* rev = dynamic_cast<const RevolveFeature*>(&feature)) {
    j["sketch_id"] = rev->sketchId;
    j["axis"] = AxisRefToJson(rev->axis);
    j["angle_deg"] = rev->angleDeg.value;
    WriteExprText(j, "angle",
                  rev->angleDeg.expr); // literals stay plain numbers (v11)
    if (rev->symmetric)
      j["symmetric"] = true;
    j["reversed"] = rev->reversed;
    j["mode"] = ExtrudeModeToString(rev->mode);
    if (!rev->regions.empty()) // v34; omit = whole sketch
      j["regions"] = rev->regions;
  } else if (auto* da = dynamic_cast<const DatumAxisFeature*>(&feature)) {
    j["kind"] = DatumAxisKindToString(da->kind);
    switch (da->kind) {
    case DatumAxisKind::TwoPoints:
      j["points"] = {DatumPointJson(da->pFrame[0], da->p0),
                     DatumPointJson(da->pFrame[1], da->p1)};
      WritePointExprs(j, "points",
                      TextsOffFrames({da->pExpr[0], da->pExpr[1]},
                                     {da->pFrame[0], da->pFrame[1]}));
      break;
    case DatumAxisKind::SketchLine:
      j["sketch_id"] = da->sketchId;
      j["entity_id"] = da->entityId;
      break;
    case DatumAxisKind::GlobalX:
    case DatumAxisKind::GlobalY:
    case DatumAxisKind::GlobalZ:
      break; // kind string is sufficient
    case DatumAxisKind::FromFit:
      j["fit"] = FitRefToJson(da->fit);
      break;
    }
  } else if (auto* fr = dynamic_cast<const FrameFeature*>(&feature)) { // v86
    j["kind"] = FrameKindToString(fr->kind);
    switch (fr->kind) {
    case FrameKind::Explicit: {
      j["origin"] = {fr->origin[0], fr->origin[1], fr->origin[2]};
      if (!fr->originExpr[0].empty() || !fr->originExpr[1].empty() ||
          !fr->originExpr[2].empty())
        j["origin_expr"] = {fr->originExpr[0], fr->originExpr[1],
                            fr->originExpr[2]};
      j["z_axis"] = Vec3ToJson(fr->zAxis);
      j["x_axis"] = Vec3ToJson(fr->xAxis);
      break;
    }
    case FrameKind::FromElement: {
      json els = json::array();
      for (const ElementRef& e : fr->elements)
        els.push_back(ElementRefJson(e));
      j["elements"] = std::move(els);
      if (fr->flip)
        j["flip"] = true;
      break;
    }
    case FrameKind::Offset: {
      j["parent_id"] = fr->parentId;
      j["offset"] = {fr->offset[0], fr->offset[1], fr->offset[2]};
      if (!fr->offsetExpr[0].empty() || !fr->offsetExpr[1].empty() ||
          !fr->offsetExpr[2].empty())
        j["offset_expr"] = {fr->offsetExpr[0], fr->offsetExpr[1],
                            fr->offsetExpr[2]};
      j["rotation_deg"] = {fr->rotationDeg[0], fr->rotationDeg[1],
                           fr->rotationDeg[2]};
      if (!fr->rotationExpr[0].empty() || !fr->rotationExpr[1].empty() ||
          !fr->rotationExpr[2].empty())
        j["rotation_expr"] = {fr->rotationExpr[0], fr->rotationExpr[1],
                              fr->rotationExpr[2]};
      break;
    }
    case FrameKind::Through: { // v272
      const auto point = [&](const char* key, const DatumPoint& p) {
        j[key] = DatumPointJson(p.frameId, p.at);
        if (p.frameId == 0)
          WriteVec3Exprs(j, key, p.expr);
      };
      point("origin", fr->throughOrigin);
      point("toward", fr->toward);
      if (fr->beside)
        point("beside", *fr->beside);
      break;
    }
    }
    if (fr->route) { // v260: what a route passing through it reads
      json rb = json::object();
      WriteExpr(rb, "bore_mm", fr->route->boreMm);
      if (fr->route->stubMm)
        WriteExpr(rb, "stub_mm", *fr->route->stubMm);
      if (fr->route->internalMm)
        WriteExpr(rb, "internal_mm", *fr->route->internalMm);
      if (fr->route->panelHoleMm) // v284: a grommet's
        WriteExpr(rb, "panel_hole_mm", *fr->route->panelHoleMm);
      j["route"] = std::move(rb);
    }
  } else if (auto* cv = dynamic_cast<const CurveFeature*>(&feature)) { // v42
    j["kind"] = Curve3DKindToString(cv->kind);
    switch (cv->kind) {
    case Curve3DKind::FitSpline:
    case Curve3DKind::ControlPoly:
    case Curve3DKind::BentPath: {
      json pts = json::array();
      for (size_t i = 0; i < cv->points.size(); i++)
        pts.push_back(DatumPointJson(cv->PointFrame(i), cv->points[i]));
      j["points"] = std::move(pts);
      WritePointExprs(j, "points",
                      TextsOffFrames(cv->pointsExpr, cv->pointFrames)); // v222
      if (cv->kind == Curve3DKind::ControlPoly)
        WriteExpr(j, "degree", cv->degree);
      if (cv->kind == Curve3DKind::BentPath) {
        WriteExpr(j, "radius", cv->radius); // the former's, to the centreline
      }
      if (cv->closed)
        j["closed"] = true;
      break;
    }
    case Curve3DKind::Hermite: { // v261: a flexible route's centreline
      json pts = json::array(), tans = json::array();
      for (size_t i = 0; i < cv->points.size(); i++)
        pts.push_back(DatumPointJson(cv->PointFrame(i), cv->points[i]));
      for (const glm::dvec3& t : cv->tangents)
        tans.push_back(Vec3ToJson(t));
      j["points"] = std::move(pts);
      WritePointExprs(j, "points",
                      TextsOffFrames(cv->pointsExpr, cv->pointFrames));
      j["tangents"] = std::move(tans);
      break;
    }
    case Curve3DKind::Helix:
      j["origin"] = Vec3ToJson(cv->axisOrigin);
      WriteVec3Exprs(j, "origin", cv->axisOriginExpr); // v222
      j["axis"] = Vec3ToJson(cv->axisDir);
      WriteExpr(j, "radius", cv->radius);
      WriteExpr(j, "pitch", cv->pitch);
      WriteExpr(j, "turns", cv->turns);
      if (!cv->rightHanded)
        j["left_handed"] = true;
      if (cv->startDeg != 0.0 || !cv->startDeg.expr.empty())
        WriteExpr(j, "start_deg", cv->startDeg); // v128
      break;
    }
  } else if (auto* boo = dynamic_cast<const BooleanFeature*>(&feature)) {
    j["target_id"] = boo->targetId;
    j["tool_id"] = boo->toolId;
    j["op"] = BooleanOpToString(boo->op);
  } else if (auto* cr = dynamic_cast<const CradleFeature*>(&feature)) {
    j["target_id"] = cr->targetId; // v211
    j["tool_id"] = cr->toolId;
    if (cr->hasClearance) {
      WriteExpr(j, "clearance_mm", cr->clearanceMm);
    }
    j["direction"] = {cr->direction.x, cr->direction.y, cr->direction.z};
    WriteVec3Exprs(j, "direction", cr->directionExpr); // v222
    if (!cr->sweep)
      j["sweep"] = false;
    if (cr->hasResolution) {
      WriteExpr(j, "resolution_mm", cr->resolutionMm);
    }
  } else if (auto* ch = dynamic_cast<const ConvexHullFeature*>(&feature)) {
    j["sources"] = ch->sources;
    if (ch->reference)
      j["reference"] = true;
    if (ch->hasDeflection)
      WriteExpr(j, "deflection_mm", ch->deflectionMm);
  } else if (auto* sv = dynamic_cast<const SweptVolumeFeature*>(&feature)) {
    // v287
    const auto chain = [](const std::vector<uint64_t>& c) -> json {
      if (c.size() == 1)
        return c.front();
      return req::OccurrenceChainText(c);
    };
    j["assembly"] = sv->assembly;
    j["studies"] = sv->studies;
    json of = json::array();
    for (const std::vector<uint64_t>& c : sv->of)
      of.push_back(chain(c));
    j["of"] = of;
    if (!sv->frame.empty())
      j["frame"] = chain(sv->frame);
    if (sv->hasClearance)
      WriteExpr(j, "clearance_mm", sv->clearanceMm);
    if (sv->hasResolution)
      WriteExpr(j, "resolution_mm", sv->resolutionMm);
    if (!sv->reference)
      j["reference"] = false;
    if (!sv->asset.empty() || !sv->refusal.empty()) {
      json snap = {{"assembly_name", sv->assemblyName}};
      if (!sv->asset.empty()) {
        snap["asset"] = sv->asset;
        snap["source_key"] = inputhash::Hex(sv->sourceKey);
      }
      if (!sv->refusal.empty())
        snap["refusal"] = sv->refusal;
      j["snapshot"] = snap;
    }
  } else if (auto* sp = dynamic_cast<const SplitFeature*>(&feature)) {
    j["body_id"] = sp->bodyId;
    if (sp->knife == SplitKnifeKind::Face) {
      j["knife"] = "face";
      j["face"] = {{"feature_id", sp->face.featureId},
                   {"element", sp->face.name}};
    } else {
      j["knife"] = "plane";
      if (sp->datumId != 0)
        j["datum_id"] = sp->datumId;
      else
        j["base_plane"] = PlaneTypeToString(sp->basePlane);
      if (sp->offset != 0.0)
        j["offset"] = sp->offset.value;
      WriteExprText(j, "offset", sp->offset.expr);
    }
  } else if (auto* rf = dynamic_cast<const RefineFeature*>(&feature)) {
    j["body_id"] = rf->bodyId;
  } else if (auto* fil = dynamic_cast<const FilletFeature*>(&feature)) {
    // type is "Fillet"/"Chamfer" (TypeName encodes the op); v17.
    WriteExpr(j, "radius", fil->radius); // literals stay plain numbers
    json arr = json::array();
    for (const auto& ref : fil->edges)
      arr.push_back(PickedRefJson(ref));
    j["edges"] = std::move(arr);
  } else if (auto* bf = dynamic_cast<const BaseFlangeFeature*>(&feature)) {
    j["sketch_id"] = bf->sketchId;
    if (bf->reversed)
      j["reversed"] = true;
    if (!bf->regions.empty())
      j["regions"] = bf->regions;
  } else if (auto* ef = dynamic_cast<const EdgeFlangeFeature*>(&feature)) {
    json arr = json::array();
    for (const auto& ref : ef->edges)
      arr.push_back(PickedRefJson(ref));
    j["edges"] = std::move(arr);
    WriteExpr(j, "length", ef->length);
    WriteExpr(j, "angle_deg", ef->angleDeg);
    if (ef->radius > 0.0)
      j["radius"] = ef->radius.value;
    WriteExprText(j, "radius", ef->radius.expr);
    if (ef->position != FlangePosition::MaterialInside)
      j["position"] = FlangePositionName(ef->position);
    if (ef->lengthMode != FlangeLengthMode::Flat)
      j["length_mode"] = FlangeLengthModeName(ef->lengthMode);
    if (ef->offsetStart != 0.0)
      j["offset_start"] = ef->offsetStart.value;
    WriteExprText(j, "offset_start", ef->offsetStart.expr);
    if (ef->offsetEnd != 0.0)
      j["offset_end"] = ef->offsetEnd.value;
    WriteExprText(j, "offset_end", ef->offsetEnd.expr);
    if (ef->reliefStyle)
      j["relief"] = sheet::ReliefStyleName(*ef->reliefStyle);
    if (ef->closedCorners)
      j["corners"] = "closed";
  } else if (auto* fp = dynamic_cast<const FlatPatternFeature*>(&feature)) {
    j["body_id"] = fp->bodyId;
    if (fp->fixedFace.IsSet())
      j["fixed_face"] = {{"feature_id", fp->fixedFace.featureId},
                         {"element", fp->fixedFace.name}};
  } else if (auto* uf = dynamic_cast<const UnfoldFeature*>(&feature)) {
    j["body_id"] = uf->bodyId;
    if (uf->fixedFace.IsSet())
      j["fixed_face"] = {{"feature_id", uf->fixedFace.featureId},
                         {"element", uf->fixedFace.name}};
    if (!uf->bendFeatures.empty())
      j["bends"] = uf->bendFeatures;
  } else if (auto* rf = dynamic_cast<const RefoldFeature*>(&feature)) {
    j["unfold_id"] = rf->unfoldId;
  } else if (auto* hm = dynamic_cast<const HemFeature*>(&feature)) {
    json arr = json::array();
    for (const auto& ref : hm->edges)
      arr.push_back(PickedRefJson(ref));
    j["edges"] = std::move(arr);
    WriteExpr(j, "length", hm->length);
    if (hm->kind != HemKind::Closed)
      j["kind"] = HemKindName(hm->kind);
    if (hm->gap > 0.0)
      j["gap"] = hm->gap.value;
    WriteExprText(j, "gap", hm->gap.expr);
    if (hm->outside)
      j["outside"] = true;
    if (hm->offsetStart != 0.0) // v116
      j["offset_start"] = hm->offsetStart.value;
    WriteExprText(j, "offset_start", hm->offsetStart.expr);
    if (hm->offsetEnd != 0.0)
      j["offset_end"] = hm->offsetEnd.value;
    WriteExprText(j, "offset_end", hm->offsetEnd.expr);
  } else if (auto* jg = dynamic_cast<const JogFeature*>(&feature)) {
    j["sketch_id"] = jg->sketchId;
    WriteExpr(j, "height", jg->height);
    if (jg->angleDeg != 90.0)
      j["angle_deg"] = jg->angleDeg.value;
    WriteExprText(j, "angle_deg", jg->angleDeg.expr);
    if (jg->flip)
      j["flip"] = true;
  } else if (auto* fo = dynamic_cast<const FoldFeature*>(&feature)) {
    j["sketch_id"] = fo->sketchId;
    if (fo->angleDeg != 90.0)
      j["angle_deg"] = fo->angleDeg.value;
    WriteExprText(j, "angle_deg", fo->angleDeg.expr);
    if (fo->radius > 0.0)
      j["radius_mm"] = fo->radius.value;
    WriteExprText(j, "radius_mm", fo->radius.expr);
    if (fo->position != sheet::FoldPosition::Centerline)
      j["position"] = FoldPositionName(fo->position);
    if (fo->side != FoldSide::Unset)
      j["side"] = FoldSideName(fo->side);
    if (fo->reverse)
      j["reverse"] = true;
  } else if (auto* cr = dynamic_cast<const CornerReliefFeature*>(&feature)) {
    j["body_id"] = cr->bodyId;
    if (cr->style != CornerReliefStyle::Circular)
      j["style"] = CornerReliefStyleName(cr->style);
    if (cr->size > 0.0)
      j["size"] = cr->size.value;
    WriteExprText(j, "size", cr->size.expr);
  } else if (auto* op = dynamic_cast<const OpeningFeature*>(&feature)) {
    j["owner"] = {{"assembly", op->assembly}};
    j["body_id"] = op->bodyId;
    j["key"] = op->key;
    j["cuts"] = OpeningCutsToJson(op->cuts);
  } else if (auto* nc = dynamic_cast<const NormalCutFeature*>(&feature)) {
    j["sketch_id"] = nc->sketchId;
    if (nc->bodyId != 0)
      j["body_id"] = nc->bodyId;
    if (!nc->regions.empty())
      j["regions"] = nc->regions;
  } else if (auto* sh = dynamic_cast<const ShellFeature*>(&feature)) {
    j["body_id"] = sh->bodyId;
    WriteExpr(j, "thickness", sh->thickness);
    json arr = json::array();
    for (const auto& ref : sh->openFaces)
      arr.push_back(PickedRefJson(ref));
    j["open_faces"] = std::move(arr);
  } else if (auto* lo = dynamic_cast<const LoftFeature*>(&feature)) {
    j["sketch_ids"] = lo->sketchIds;
    if (lo->pathId != 0) // v45; omit for a classic (guideless) loft
      j["path_id"] = lo->pathId;
    if (lo->guideId != 0)
      j["guide_id"] = lo->guideId;
    j["mode"] = ExtrudeModeToString(lo->mode);
  } else if (auto* sw = dynamic_cast<const SweepFeature*>(&feature)) {
    j["profile_id"] = sw->profileSketchId;
    j["path_id"] = sw->pathSketchId;
    if (sw->guideId != 0) // v44; omit when there's no guide
      j["guide_id"] = sw->guideId;
    j["mode"] = ExtrudeModeToString(sw->mode);
    if (sw->frame != SweepFrame::CorrectedFrenet) // v43; omit the default
      j["frame"] = sw->frame == SweepFrame::Frenet  ? "frenet"
                   : sw->frame == SweepFrame::Fixed ? "fixed"
                                                    : "corrected_frenet";
  } else if (auto* pi = dynamic_cast<const PipeFeature*>(&feature)) { // v43
    j["path_id"] = pi->pathId;
    WriteExpr(j, "outer_diameter", pi->outerDiameter);
    if (pi->wallThickness != 0.0)
      j["wall_thickness"] = pi->wallThickness.value;
    WriteExprText(j, "wall_thickness", pi->wallThickness.expr);
    j["mode"] = ExtrudeModeToString(pi->mode);
  } else if (auto* rb = dynamic_cast<const RibFeature*>(&feature)) {
    j["sketch_id"] = rb->sketchId;
    WriteExpr(j, "thickness", rb->thickness);
    if (rb->flipDirection)
      j["flip"] = true;
    if (rb->bodyId != 0)
      j["body_id"] = rb->bodyId;
  } else if (auto* th = dynamic_cast<const ThreadFeature*>(&feature)) {
    j["face"] = PickedRefJson(th->face);
    j["designation"] = th->designation;
    WriteExpr(j, "pitch", th->pitch);
    j["allow_engagement"] = th->allowEngagement;
    WriteExpr(j, "minimum_engagement", th->minimumEngagement);
    if (!th->threadClass.empty())
      j["thread_class"] = th->threadClass;
    if (th->length > 0.0)
      j["length"] = th->length.value;
    WriteExprText(j, "length", th->length.expr);
    if (th->modeled)
      j["modeled"] = true;
    if (!th->rightHanded)
      j["hand"] = "left"; // v140; absent = right, as every thread before it
    if (th->flankDeg != 30.0 || th->flankDeg.Bound())
      j["flank_angle_deg"] = th->flankDeg.value; // v173; absent = the ISO 30
    WriteExprText(j, "flank_angle_deg", th->flankDeg.expr);
  } else if (auto* cp = dynamic_cast<const CamProfileFeature*>(&feature)) {
    // v198 (docs/modeling/cam-profiles.md)
    if (!cp->face.name.empty())
      j["face"] = {{"feature_id", cp->face.featureId},
                   {"element", cp->face.name}};
    if (cp->frameId != 0)
      j["frame"] = cp->frameId;
    if (cp->baseRadius > 0.0)
      j["base_radius_mm"] = cp->baseRadius.value;
    WriteExprText(j, "base_radius_mm", cp->baseRadius.expr);
    if (cp->width > 0.0)
      j["width_mm"] = cp->width.value;
    WriteExprText(j, "width_mm", cp->width.expr);
    j["turn"] = cp->ccw ? "ccw" : "cw";
    j["body"] = cp->newBody ? "new" : "add";
    const bool turns =
        cp->followerSet && cp->follower.motion == cammech::FollowerMotion::Turn;
    if (!cp->motion.lift.empty()) {
      json lift = json::array();
      for (const auto& [a, l] : cp->motion.lift)
        lift.push_back({a, l});
      j["lift"] = std::move(lift);
      // v224: [angle, lift] texts per entry, when one is bound.
      bool bound = false;
      for (const auto& e : cp->liftExpr)
        bound = bound || !e[0].empty() || !e[1].empty();
      if (bound && cp->liftExpr.size() == cp->motion.lift.size()) {
        json texts = json::array();
        for (const auto& e : cp->liftExpr)
          texts.push_back({e[0], e[1]});
        j["lift_expr"] = std::move(texts);
      }
    }
    if (!cp->motion.segments.empty()) {
      json segs = json::array();
      for (size_t k = 0; k < cp->motion.segments.size(); k++) {
        const cammech::Segment& sg = cp->motion.segments[k];
        const bool texts = k < cp->segmentExpr.size();
        json sj{{"to_deg", sg.toDeg}, {"law", cammech::LawName(sg.law)}};
        if (texts)
          WriteExprText(sj, "to_deg", cp->segmentExpr[k][0]); // v224
        if (sg.law != cammech::Law::Dwell) {
          const char* key = turns ? "rise_deg" : "rise_mm";
          sj[key] = sg.rise;
          if (texts)
            WriteExprText(sj, key, cp->segmentExpr[k][1]);
        }
        segs.push_back(std::move(sj));
      }
      j["segments"] = std::move(segs);
    }
    if (cp->followerSet) {
      const cammech::FollowerSpec& f = cp->follower;
      json fj{{"kind", cammech::FollowerKindName(f.kind)},
              {"motion", cammech::FollowerMotionName(f.motion)},
              {"radius_mm", f.radiusMm}};
      const CamProfileFeature::FollowerExprs& fx = cp->followerExpr;
      WriteExprText(fj, "radius_mm", fx.radius); // v224
      if (f.motion == cammech::FollowerMotion::Slide) {
        if (f.offsetMm != 0.0 || !fx.offset.empty())
          fj["offset_mm"] = f.offsetMm;
        WriteExprText(fj, "offset_mm", fx.offset);
      } else {
        fj["pivot_mm"] = {f.pivotXMm, f.pivotYMm};
        WriteVec2Exprs(fj, "pivot_mm", fx.pivot);
        fj["arm_mm"] = f.armMm;
        WriteExprText(fj, "arm_mm", fx.arm);
      }
      j["follower"] = std::move(fj);
    }
  } else if (auto* wo = dynamic_cast<const WormFeature*>(&feature)) {
    j["face"] = {{"feature_id", wo->face.featureId},
                 {"element", wo->face.name}};
    if (wo->module > 0.0)
      j["module"] = wo->module.value;
    WriteExprText(j, "module", wo->module.expr);
    WriteExpr(j, "starts", wo->starts);
    WriteExpr(j, "pressure_angle_deg", wo->pressureDeg);
    j["hand"] = wo->rightHanded ? "right" : "left";
    if (wo->backlash > 0.0)
      j["backlash"] = wo->backlash.value;
    WriteExprText(j, "backlash", wo->backlash.expr);
    if (wo->length > 0.0)
      j["length"] = wo->length.value;
    WriteExprText(j, "length", wo->length.expr);
  } else if (auto* ww = dynamic_cast<const WormWheelFeature*>(&feature)) {
    j["face"] = {{"feature_id", ww->face.featureId},
                 {"element", ww->face.name}};
    if (ww->module > 0.0)
      j["module"] = ww->module.value;
    WriteExprText(j, "module", ww->module.expr);
    WriteExpr(j, "teeth", ww->teeth);
    WriteExpr(j, "starts", ww->starts);
    if (ww->wormDiameter > 0.0)
      j["worm_diameter"] = ww->wormDiameter.value;
    WriteExprText(j, "worm_diameter", ww->wormDiameter.expr);
    WriteExpr(j, "pressure_angle_deg", ww->pressureDeg);
    j["hand"] = ww->rightHanded ? "right" : "left";
  } else if (auto* hp = dynamic_cast<const HolePatternFeature*>(&feature)) {
    if (hp->frameId != 0)
      j["anchor"] = {{"frame", hp->frameId}};
    else
      j["anchor"] = {
          {"face",
           {{"feature_id", hp->face.featureId}, {"element", hp->face.name}}}};
    j["origin_mm"] = {hp->origin[0], hp->origin[1]};
    WriteVec2Exprs(j, "origin_mm", hp->originExpr);
    WriteExpr(j, "rotation_deg", hp->rotationDeg);
    if (hp->copy) {
      // v271: a copy of another part's pattern. Its holes and thread are
      // the snapshot, in the SOURCE's joint frame
      // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
      j["source"] = {{"part", hp->sourcePart}, {"pattern", hp->sourcePattern}};
      j["source_name"] = hp->sourceName;
      // A face meets its source face to face: opposed, said or not.
      if (hp->facing || hp->face.IsSet())
        j["facing"] =
            hp->facing == HolePatternFeature::Facing::Same ? "same" : "opposed";
      j["follow"] = hp->follow;
      json holes = json::array();
      for (const HolePatternFeature::SnapshotHole& h : hp->snapshot)
        holes.push_back({{"id", h.id}, {"u_mm", h.uv.x}, {"v_mm", h.uv.y}});
      json snap = {{"holes", std::move(holes)}};
      if (hp->sourceKey != 0)
        snap["source_key"] = inputhash::Hex(hp->sourceKey);
      if (!hp->thread.empty())
        snap["thread"] = hp->thread;
      j["snapshot"] = std::move(snap);
    } else if (hp->sketchId != 0) {
      j["sketch_id"] = hp->sketchId;
    } else {
      json pts = json::array();
      json texts = json::array();
      bool bound = false;
      for (size_t i = 0; i < hp->points.size(); i++) {
        pts.push_back({hp->points[i].x, hp->points[i].y});
        const Vec2Exprs t =
            i < hp->pointExprs.size() ? hp->pointExprs[i] : Vec2Exprs{};
        bound = bound || AnyBound(t);
        texts.push_back({t[0], t[1]});
      }
      j["points_mm"] = std::move(pts);
      if (bound)
        j["points_mm_expr"] = std::move(texts);
    }
    if (!hp->copy && !hp->thread.empty())
      j["thread"] = hp->thread;
  } else if (auto* ho = dynamic_cast<const HoleFeature*>(&feature)) {
    if (ho->patternId != 0)
      j["pattern"] = ho->patternId;
    else
      j["sketch_id"] = ho->sketchId;
    j["hole_kind"] = HoleKindToString(ho->kind);
    // The diameter is written either way — it is what the kernel cut, and a
    // reader that knows nothing about fits still gets a correct hole. When a
    // fit is recorded it is ALSO the thing that derives it on the next
    // regeneration, so the two cannot drift.
    WriteExpr(j, "diameter", ho->diameter);
    // On a pattern, `fit: {kind}` takes the pattern's thread.
    if (!ho->fitThread.empty() ||
        (ho->patternId != 0 && !ho->fitKind.empty())) {
      nlohmann::json fit = {{"kind", ho->fitKind}};
      if (!ho->fitThread.empty())
        fit["thread"] = ho->fitThread;
      if (ho->fitPitch > 0.0)
        fit["pitch"] = ho->fitPitch.value; // omitted = the coarse pitch
      WriteExprText(fit, "pitch", ho->fitPitch.expr);
      j["fit"] = fit;
    }
    WriteExpr(j, "depth", ho->depth);
    if (ho->through)
      j["through"] = true;
    // v148: each written only when stated; absent is derived
    // (docs/modeling/holes-and-threads.md#hole).
    if (ho->pointAngleDeg > 0.0)
      j["drill_point_deg"] = ho->pointAngleDeg.value;
    WriteExprText(j, "drill_point_deg", ho->pointAngleDeg.expr);
    if (ho->threadDepth > 0.0)
      j["thread_depth"] = ho->threadDepth.value;
    WriteExprText(j, "thread_depth", ho->threadDepth.expr);
    if (ho->printed != HolePrinted::Round) // v183; absent = round
      j["printed"] = HolePrintedName(ho->printed);
    if (ho->kind == HoleKind::Counterbore) {
      WriteExpr(j, "cb_diameter", ho->cbDiameter);
      WriteExpr(j, "cb_depth", ho->cbDepth);
    } else if (ho->kind == HoleKind::Countersink) {
      WriteExpr(j, "cs_diameter", ho->csDiameter);
      WriteExpr(j, "cs_depth", ho->csDepth);
    }
  } else if (auto* del = dynamic_cast<const DeleteFaceFeature*>(&feature)) {
    j["body_id"] = del->bodyId;
    j["faces"] = DirectFacesToJson(del->faces, del->fingerprints);
  } else if (auto* off = dynamic_cast<const OffsetFaceFeature*>(&feature)) {
    j["body_id"] = off->bodyId;
    j["faces"] = DirectFacesToJson(off->faces, off->fingerprints);
    WriteExpr(j, "distance_mm", off->distance);
  } else if (auto* mv = dynamic_cast<const MoveFaceFeature*>(&feature)) {
    j["body_id"] = mv->bodyId;
    j["faces"] = DirectFacesToJson(mv->faces, mv->fingerprints);
    j["translate_mm"] = {mv->translate.x, mv->translate.y, mv->translate.z};
    if (std::any_of(mv->translateExpr.begin(), mv->translateExpr.end(),
                    [](const std::string& e) { return !e.empty(); }))
      j["translate_mm_expr"] = mv->translateExpr;
    if (mv->rotateDeg != 0.0 || !mv->rotateDeg.expr.empty()) {
      WriteExpr(j, "rotate_deg", mv->rotateDeg);
      j["axis"] = AxisRefToJson(mv->axis);
    }
  } else if (auto* rp = dynamic_cast<const ReplaceFaceFeature*>(&feature)) {
    j["body_id"] = rp->bodyId;
    j["face"] = DirectFaceToJson(rp->face, rp->fingerprints);
    json t;
    switch (rp->targetKind) {
    case ReplaceTargetKind::Plane:
      t["kind"] = "plane";
      if (rp->targetId != 0)
        t["datum_id"] = rp->targetId;
      else
        t["base_plane"] = PlaneTypeToString(rp->basePlane);
      break;
    case ReplaceTargetKind::Sketch:
      t = {{"kind", "sketch"}, {"sketch_id", rp->targetId}};
      break;
    case ReplaceTargetKind::Face:
      t = {{"kind", "face"},
           {"face", DirectFaceToJson(rp->targetFace, rp->fingerprints)}};
      break;
    }
    j["target"] = std::move(t);
  } else if (auto* dr = dynamic_cast<const DraftFeature*>(&feature)) {
    j["body_id"] = dr->bodyId;
    j["angle_deg"] = dr->angleDeg.value;
    WriteExprText(j, "angle", dr->angleDeg.expr);
    j["neutral_plane"] = PlaneTypeToString(dr->neutralPlane);
    json arr = json::array();
    for (const auto& ref : dr->faces)
      arr.push_back(PickedRefJson(ref));
    j["faces"] = std::move(arr);
  } else if (auto* pat = dynamic_cast<const PatternFeature*>(&feature)) {
    j["kind"] = PatternKindToString(pat->kind);
    j["source_id"] = pat->sourceId;
    if (!pat->sources.empty()) // v288
      j["sources"] = pat->sources;
    if (pat->allBodies) // v288
      j["all_bodies"] = true;
    if (pat->kind == PatternKind::Mirror) {
      if (pat->planeId != 0)
        j["parent_id"] = pat->planeId;
      else
        j["base_plane"] = PlaneTypeToString(pat->basePlane);
    } else {
      j["axis"] = AxisRefToJson(pat->axis);
      WriteExpr(j, "count", pat->count);
      if (pat->kind == PatternKind::Linear) {
        WriteExpr(j, "spacing", pat->spacing);
      } else { // Circular
        j["angle_deg"] = pat->angleDeg.value;
        WriteExprText(j, "angle", pat->angleDeg.expr);
      }
    }
  } else if (auto* cope = dynamic_cast<const CopeFeature*>(&feature)) {
    j["member_id"] = cope->memberId;
    j["against"] = cope->against;
    if (!cope->mitre.empty())
      j["mitre"] = cope->mitre;
    if (cope->gap > 0.0)
      j["gap"] = cope->gap.value;
    WriteExprText(j, "gap", cope->gap.expr);
  } else {
    throw std::runtime_error("Unserializable feature type: " +
                             feature.TypeName());
  }
  return j;
}

int DocumentFormatVersion() { return kVersion; }

// Keep in lockstep with the FeatureFromJson chain below (one entry per
// `type ==` branch; Fillet/Chamfer share a branch but are distinct types).
//
// Fields EVERY type accepts, so no row repeats them: `name?`, `id?`,
// `material?` (a slug from describe.material_slugs — an unrecognised one is
// REFUSED naming the accepted set, so it cannot arrive here through
// add_feature or modify_feature the way it used to), `appearance?`,
// `face_appearance?` [{element, and an appearance's fields}] (v164).
static constexpr FeatureTypeInfo kFeatureTypes[] = {
    {"Sketch", 1,
     "plane {origin, normal, uAxis} (in-plane V = normal x uAxis!), entities "
     "[{type: line|circle|arc|ellipse|ellipse_arc|spline|point|text|rect, "
     "...}], name?, "
     "face_ref? {feature_id, element} (sketch ON a body face), plane_ref? "
     "(the id of a DatumPlane, another Sketch or a Frame whose plane this "
     "one follows; or a Derived's id, with plane_ref_sketch? the id of the "
     "copied sketch it follows), external? "
     "[{feature_id, element, kind: face|edge, fingerprint?} | {kind: "
     "section, fit: polyline|arcs|spline, bodies?, tolerance_mm?}] — live "
     "projected construction geometry of another body, the same thing "
     "project_geometry adds to an existing sketch (a projected hole edge is a "
     "circle, and Hole takes circle centres, so a hole pattern needs no "
     "coordinates). An Import's element gets a fingerprint {element, shape, "
     "length_mm|area_mm2, centroid_mm}, taken when first projected: a changed "
     "file's renumbered element is followed by it, and one the file no longer "
     "holds fails the sketch naming it, never the element under its index. "
     "A section is where the sketch's plane cuts the bodies (creating-feature "
     "ids; absent = every body before it), refitted every regeneration to "
     "tolerance_mm (absent = derived from their size), what project_section "
     "adds",
     "plane:object, entities?:object[], constraints?:object[], "
     "face_ref?:object, plane_ref?:int>=0|string, plane_ref_sketch?:int>=0, "
     "external?:object[], derived_ops?:object[], images?:object[], "
     "next_image_id?:int, traced?:object[]"},
    {"Extrude", 1,
     "sketch_id, distance (+_expr), mode: new_body|add|cut, end_mode?: "
     "blind|symmetric|two_sided|up_to_face|through_all|through_all_both "
     "(a cut through everything, from the sketch plane or both ways from "
     "it), distance2? (+_expr), "
     "reversed?, regions?, end_target?, thin? {thickness (+_expr), side: "
     "out|in|both} (a wall of that thickness along the profile instead of a "
     "filled face); extrudes along +plane normal. twist_deg? (+twist_expr): "
     "degrees the profile turns about the normal through the sketch origin "
     "over the length, right-handed about the direction of travel (a "
     "helical gear, a twisted vase); blind or symmetric, not thin. "
     "herringbone?: true climbs the first half at that rate and back over "
     "the second (a V). taper_deg? (+taper_expr): every wall leans IN by "
     "that many degrees from the extrude direction over the length "
     "(negative leans out), the sketch the section at its plane -- a "
     "boss or a cam lobe whose underside prints at 45; blind, not thin, "
     "not twisted; refused past the angle at which the profile closes up, "
     "naming it (docs/modeling/README.md#tapered-extrudes). bodies? (cut "
     "only): the creating-feature ids of the bodies it cuts, every other "
     "left whole (absent = every body)",
     "sketch_id:int>=0, distance?:number, distance_expr?:string, "
     "mode?:'new_body'|'add'|'cut', "
     "end_mode?:'blind'|'symmetric'|'two_sided'|'up_to_face'|'through_all'|"
     "'through_all_both', "
     "distance2?:number, distance2_expr?:string, reversed?:bool, "
     "regions?:any[], end_target?:object, thin?:object, "
     "twist_deg?:number, twist_expr?:string, herringbone?:bool, "
     "taper_deg?:number, taper_expr?:string, bodies?:int[]"},
    // A primitive asked for through add_feature is EXPANDED into a Sketch
    // and an Extrude/Revolve (core/Primitives.h); these rows are
    // that dialect. A stored Box/Sphere/Cylinder (position/center, from an
    // older document) still loads, and nothing new creates one.
    {"Box", 1,
     "on: Top|Front|Right, {feature_id, element} (a planar face) or "
     "{feature_id} (a DatumPlane, Sketch or Frame) — required; width (u), "
     "depth (v), height (along the normal) mm, each +_expr, defaults sized "
     "from what it is on; offset [u, v] mm (+offset_expr) of its centre, or "
     "of its low corner with centered: false; mode: new_body|add|cut; "
     "reversed?; ids? [solid, sketch] pins the two feature ids. Stored as a "
     "Sketch + Extrude, one undo step",
     "on:string|object, width?:number, width_expr?:string, "
     "depth?:number, depth_expr?:string, height?:number, "
     "height_expr?:string, offset?:number[], offset_expr?:string[], "
     "centered?:bool, mode?:'new_body'|'add'|'cut', reversed?:bool, "
     "ids?:int[]"},
    {"Sphere", 1,
     "on (as Box) — required; diameter OR radius mm (+_expr); offset [u, v] "
     "mm (+offset_expr) of its centre, which lies ON the plane; mode. Stored "
     "as a Sketch (a half disc) + a Revolve",
     "on:string|object, diameter?:number, diameter_expr?:string, "
     "radius?:number, radius_expr?:string, offset?:number[], "
     "offset_expr?:string[], mode?:'new_body'|'add'|'cut', ids?:int[]"},
    {"Cylinder", 1,
     "on (as Box) — required; diameter OR radius mm, height mm (each "
     "+_expr); offset [u, v] mm (+offset_expr) of its axis; mode; reversed?. "
     "Stored as a Sketch (a circle) + an Extrude along the normal",
     "on:string|object, diameter?:number, diameter_expr?:string, "
     "radius?:number, radius_expr?:string, height?:number, "
     "height_expr?:string, offset?:number[], offset_expr?:string[], "
     "mode?:'new_body'|'add'|'cut', reversed?:bool, ids?:int[]"},
    {"Fastener", 69,
     "standard: iso4762|iso14579|iso4017|iso4014 (hex head bolt threaded "
     "over its last b only; a length at or under b refused)|iso10642|"
     "iso7380 (screws), "
     "asme_b18_3 (inch socket head cap screw, size a UNC designation such as "
     "1/4-20), iso4032, iso7040, iso7042, asme_b18_2_2, asme_b18_16_6 (nuts: "
     "metric plain, nylon-insert and all-metal lock; inch plain and "
     "nylon-insert lock), iso7089 (washer); size (a key in that table, "
     "e.g. M6); length "
     "(+_expr) mm — under the head, or OVERALL for a countersunk one, and "
     "omitted for a nut or a washer; drive?: leave empty for the one the "
     "standard is made with. Every other dimension is READ from the table — "
     "an unstocked size is refused naming the nearest that are stocked "
     "(docs/parts/README.md); property_class?: the property class, "
     "8.8|10.9|12.9 "
     "(ISO 898-1) or A2-70|A4-80 (ISO 3506-1), a metric screw's only "
     "(docs/parts/README.md#what-a-bolt-carries)",
     "standard:string, size:string, length?:number, "
     "length_expr?:string, drive?:string, property_class?:string"},
    {"CamProfile", 198,
     "face (the CYLINDRICAL outside of the shaft or hub the cam goes on: its "
     "axis, base radius and width) | frame (a Frame feature id: Z the axis, "
     "X the cam's zero; then base_radius_mm and width_mm are required), "
     "base_radius_mm? (+_expr; omitted = the hub's radius), width_mm? "
     "(+_expr; omitted = the hub's length), the motion: lift? [[angle_deg, "
     "lift_mm | lift_deg], ...] (wrapping one turn, as a cam relation's) OR "
     "segments? [{to_deg, rise_mm | rise_deg, law: "
     "cycloidal|harmonic|poly345|dwell|drop}] closing the turn at 360 and "
     "rising as much as they fall (a drop is a step: to_deg where the one "
     "before ended, rise negative) — omitted = rise half the base radius, "
     "cycloidal 120/60/120/60; follower? {kind: roller|flat|knife, motion: "
     "slide|turn, radius_mm (a knife's tip; 0 = sharp), offset_mm? (slide: "
     "the line's offset from the axis), pivot_mm [x, y] and arm_mm (turn)} "
     "— omitted = a radial roller a third of the base radius; turn? ccw|cw "
     "(the sense the cam is driven in); body? new|add (add: fused into the "
     "picked hub). Cuts the exact envelope as a B-spline and extrudes it; "
     "undercut is refused with its angles and the base radius that clears "
     "it. get_state reports the pressure angle, radii and fit deviation "
     "(docs/modeling/cam-profiles.md)",
     "face^place:object, frame^place:int|string|object, "
     "base_radius_mm?:number, "
     "base_radius_mm_expr?:string, width_mm?:number, width_mm_expr?:string, "
     "lift?:any, segments?:object[], follower?:object, "
     "turn?:'ccw'|'cw', body?:'new'|'add'"},
    {"Worm", 146,
     "face (the blank's cylindrical OUTSIDE: the worm's tip), module? "
     "(+_expr) mm (axial; omitted = tip dia / 12, a diameter quotient of 10), "
     "starts? (1), pressure_angle_deg? (20), hand? right|left, backlash? mm "
     "(axial; each flank thinned by half), length? mm (0 = the whole face). "
     "Cuts a ZA worm into the blank; the pitch diameter is the tip less two "
     "modules. get_state reports the lead angle and whether it self-locks "
     "(docs/modeling/worm-gears.md)",
     "face:object, module?:number, module_expr?:string, starts?:int, "
     "starts_expr?:string, pressure_angle_deg?:number, "
     "pressure_angle_deg_expr?:string, hand?:'right'|'left', "
     "backlash?:number, backlash_expr?:string, length?:number, "
     "length_expr?:string"},
    {"WormWheel", 146,
     "face (the blank's cylindrical OUTSIDE: the rim; its length is the face "
     "width), teeth? (40), module? (+_expr) mm (omitted = rim dia / (teeth + "
     "3)), and the mating worm's starts? (1), worm_diameter? mm (its pitch "
     "diameter; omitted = 10 modules), pressure_angle_deg? (20), hand? "
     "right|left. Hobs the wheel: throat, tip and enveloping teeth. "
     "get_state reports the centre distance, the ratio and self-locking "
     "(docs/modeling/worm-gears.md)",
     "face:object, teeth?:int, teeth_expr?:string, module?:number, "
     "module_expr?:string, starts?:int, starts_expr?:string, "
     "worm_diameter?:number, worm_diameter_expr?:string, "
     "pressure_angle_deg?:number, pressure_angle_deg_expr?:string, "
     "hand?:'right'|'left'"},
    {"Bearing", 141,
     "designation: an ISO 15 radial ball bearing — deep-groove series "
     "618/619/60/62/63 at bores 3 to 100 mm (\"6200\", \"608\", "
     "\"61814\"), or angular-contact 718/70/72 at bores 10 to 100 with its "
     "contact angle written (\"7208 B\" 40, \"7008 AC\" 25, \"71816 C\" "
     "15). d, D, B and the chamfer are READ from the table; an unknown "
     "designation is refused naming the ones carried. Faces are named "
     "<id>/bore, /outside, /inner_side_a|b, /outer_side_a|b, /shield_a|b; "
     "side A on z = 0, an angular-contact bearing's back face "
     "(docs/parts/README.md#bearings)",
     "designation:string"},
    {"SphericalBearing", 245,
     "designation: the OUTER RING of an ISO 12240-1 series E radial "
     "spherical plain bearing (\"GE 12 E\", \"GE 20 ES\"; SKF's catalogue "
     "rows). Its ball is a SphericalInnerRing of the same designation: "
     "add_spherical_bearing places both and the ball mate between them. "
     "Sphere centre on the origin, axis +Z; faces <id>/sphere, /outside, "
     "/side_a|b (docs/parts/README.md#spherical-plain-bearings-and-rod-ends)",
     "designation:string"},
    {"RodEnd", 245,
     "designation: the HOUSING of a rod end, ISO 12240-4 series K "
     "(\"SIKAC 8 M\" female, \"SAKAC 8 M\" male) or E (\"SI 10 E\", "
     "\"SA 10 E\"); an L in the prefix is the left-hand thread "
     "(\"SILKAC 8 M\"). Eye centre on the origin, bore axis +Z, shank along "
     "+X to its end at x = h. Its ball is a SphericalInnerRing of the same "
     "designation; add_rod_end places both. Faces <id>/sphere, /outside, "
     "/thread (a ThreadRegion of its hand), /shank_end "
     "(docs/parts/README.md#rod-ends)",
     "designation:string"},
    {"SphericalInnerRing", 245,
     "designation: the BALL (inner ring) of a spherical plain bearing or a "
     "rod end, by that bearing's designation. Bought with it: the BOM folds "
     "it into its bearing's row. Centre on the origin, bore axis +Z; faces "
     "<id>/bore, /sphere, /side_a|b",
     "designation:string"},
    {"HoseClamp", 288,
     "size: a DIN 3017-1 form A worm-drive clamp's range x band ('20-32x9'; "
     "list_hose_clamps lists them), clamp_d_mm (+_expr): the diameter it is "
     "closed on, within its range. Read from the table, never "
     "interpolated. SIMPLIFIED: the band and a housing envelope; band "
     "inside <id>/bore on the diameter, axis +Z, centred on z = 0, "
     "housing on +X. In an assembly add_hose_clamp or fit_hose_clamp "
     "places one (docs/parts/README.md#hose-clamps)",
     "size:string, clamp_d_mm?:number, clamp_d_mm_expr?:string"},
    {"RetainingRing", 156,
     "standard: din471 (external, for a shaft, sizes 3-56) | din472 "
     "(internal, for a bore, sizes 8-72); size: the nominal shaft or bore "
     "diameter in mm (25). Thickness, free diameter and section are READ "
     "from the table; a size it does not carry is refused naming the nearest "
     "and the list. A flat annulus at the FREE diameter (no opening, no "
     "lugs). Faces <id>/bore, /outside, /ring_side_a|b; axis +Z, side A on "
     "z = 0. In an assembly, add_retaining_ring places one "
     "(docs/parts/README.md#retaining-rings)",
     "standard:'din471'|'din472', size?:number, size_expr?:string"},
    {"RetainingRingGroove", 156,
     "face {feature_id, element} (a CYLINDRICAL face: a shaft takes din471, "
     "a bore din472), from {feature_id, element} (a circular edge at ONE END "
     "of that face: the side of what the ring holds, e.g. the shoulder a "
     "bearing sits on), offset (+_expr) mm from that edge to the groove's "
     "near flank (the bearing's width, for a bearing held between a "
     "shoulder and the ring), standard? (must be the face's). Cuts the "
     "table's groove: diameter d2, width m. REFUSED when the face's diameter "
     "is not a carried size, when the groove runs off the face, or when "
     "less than the edge distance n is left past it. Faces <id>/groove_floor, "
     "/groove_flank_a (the near flank, the one a ring bears on), "
     "/groove_flank_b (docs/parts/README.md#the-groove)",
     "face:object, from:object, offset:number, offset_expr?:string, "
     "standard?:'din471'|'din472'"},
    {"SnapHook", 238,
     "face {feature_id, element} (a FLAT face of the body the hook grows "
     "from), at_mm? [x, y, z] (a point on it, in the part's frame; omitted = "
     "the face's centroid), toward [x, y, z] (the way the nose points, IN "
     "the face's plane; the hook bends away from it), and its sizes, each "
     "(+_expr) and each derived when omitted: length_mm (the root to the "
     "catch; or catch_thickness_mm, what it passes through, plus the print's "
     "gap a side), thickness_mm at the root and undercut_mm (how proud the "
     "nose stands, which is how far it bends) - give ONE and the other puts "
     "the root at the permissible strain, the thickness rounded DOWN to "
     "whole wall lines or layers; tip_thickness_mm (the root's), width_mm "
     "(half the length), lip_mm (twice the undercut), root_radius_mm (half "
     "the thickness), insertion_deg (the ramp from the beam's axis, 30), "
     "retention_deg (the catch face, 90: holds for good; less lets go under "
     "a pull), design_factor (1 over a strain the print profile measured, 2 "
     "over a data sheet's yield strain), friction (0.3, assumed). Fused "
     "into the face's body. The permissible strain is the print profile's "
     "snap strain for the way the hook lies to the print direction, else "
     "the material's yield_strain_pct, said to be unmeasured. REFUSED, "
     "naming what to give: a curved face, a point off it, a toward out of "
     "its plane, no length and no catch, neither thickness nor undercut, a "
     "derived size with no print process (set_print_process) or a profile "
     "without the line width or layer, an undercut not under the tip's "
     "thickness, a lip under the undercut or shorter than its faces, a hook "
     "that leaves the face. The reply's `report` gives every size as built, "
     "`derived`, the root strain (nominal, concentration, with it), the "
     "limit and where it is from, the forces and the tip's slope. Faces "
     "<id>/root_fillet_front (the nose's side, the one stretched), "
     "/root_fillet_back, /catch, /land, /ramp, /tip, /flank_front, "
     "/flank_back, /flank_left, /flank_right "
     "(docs/modeling/README.md#snap-hook)",
     "face:object, at_mm?:number[], toward:number[], length_mm?:number, "
     "length_mm_expr?:string, thickness_mm?:number, "
     "thickness_mm_expr?:string, tip_thickness_mm?:number, "
     "tip_thickness_mm_expr?:string, width_mm?:number, "
     "width_mm_expr?:string, undercut_mm?:number, undercut_mm_expr?:string, "
     "lip_mm?:number, lip_mm_expr?:string, root_radius_mm?:number, "
     "root_radius_mm_expr?:string, catch_thickness_mm?:number, "
     "catch_thickness_mm_expr?:string, insertion_deg?:number, "
     "insertion_deg_expr?:string, retention_deg?:number, "
     "retention_deg_expr?:string, design_factor?:number, "
     "design_factor_expr?:string, friction?:number, friction_expr?:string"},
    {"BaseFlange", 109,
     "sketch_id, reversed?, regions? - the FIRST wall of a sheet part: the "
     "closed profile thickened by the document's sheet-metal thickness, so "
     "it takes no thickness of its own (set_sheet_metal_rules first, or it "
     "REFUSES - a blank is cut from one sheet). The profile is the inside "
     "face; `reversed` grows the material the other way",
     "sketch_id:int>=0, reversed?:bool, regions?:any[]"},
    {"EdgeFlange", 109,
     "edges [{feature_id, element}] (STRAIGHT edges of a flat panel of one "
     "sheet body), length (+_expr) mm, angle_deg (+_expr, default 90 - the "
     "bend's included sweep), radius? (+_expr) mm (omitted = the document's "
     "bend radius), position?: material_inside (default) | material_outside "
     "| bend_outside - which mold line the picked edge marks, length_mode?: "
     "flat (default, the wall past the bend) | outside | inside - which "
     "dimension `length` states, offset_start?/offset_end? (+_expr) mm - "
     "insets that stop the bend line INSIDE the panel and so call for "
     "relief, relief?: none|rectangular|obround|tear (omitted = the "
     "document's), corners?: open (default) | closed - carry two flanges "
     "that meet at a square corner past it and mitre them shut. One bend "
     "per edge, each recorded on the body; edges meeting at a corner whose "
     "flanges would overlap are always mitred",
     "edges:object[], length?:number, length_expr?:string, "
     "angle_deg?:number, angle_deg_expr?:string, radius?:number, "
     "radius_expr?:string, "
     "position?:'material_inside'|'material_outside'|'bend_outside', "
     "length_mode?:'flat'|'outside'|'inside', offset_start?:number, "
     "offset_start_expr?:string, offset_end?:number, "
     "offset_end_expr?:string, "
     "relief?:'none'|'rectangular'|'obround'|'tear', "
     "corners?:'open'|'closed'"},
    {"FlatPattern", 110,
     "body_id (the sheet body's created_by), fixed_face? {feature_id, "
     "element} - the BLANK: the body laid flat, replacing its shape in "
     "place rather than adding a second body (a folded part and its blank "
     "occupy the same space). Author it SUPPRESSED and put it in a "
     "configuration's `unsuppressed_features` to switch between folded and "
     "flat. Must sit after every feature that reshapes the sheet, since it "
     "flattens from the bends those features recorded",
     "body_id:int>=0, fixed_face?:object"},
    {"Unfold", 111,
     "body_id (the sheet body's created_by), fixed_face? {feature_id, "
     "element}, bends? [the ids of the flange features whose bends to lay "
     "flat; omitted = all] - lays those bends flat IN PLACE so the features "
     "after it are drawn and cut in the flat; a Refold folds them back, "
     "carrying every through-thickness cut across each crease onto the bend",
     "body_id:int>=0, fixed_face?:object, bends?:int[]"},
    {"Refold", 111,
     "unfold_id - folds back up every bend that Unfold laid flat. A cut made "
     "between the two that crosses a crease is WRAPPED onto the bend; one "
     "that does not go right through the sheet is refused, since the "
     "neutral-axis map cannot carry it",
     "unfold_id:int>=0"},
    {"Hem", 112,
     "edges [{feature_id, element}] (straight panel edges, as EdgeFlange), "
     "length (+_expr) mm - the return past the fold, kind?: closed "
     "(default; the return lies a tenth of the sheet off the panel) | open, "
     "gap? (+_expr) mm (open only; omitted = one thickness), outside? - "
     "fold starting AT the edge instead of keeping the drawn outline, "
     "offset_start?/offset_end? (+_expr) mm (v116) - insets from the ends of "
     "the picked edge: a hem running the full length of a pan's wall meets "
     "the wall beside it at the corner and fuses to it, and the part then "
     "flattens from no blank. A hem is crushed, so it is exempt from the "
     "minimum bend radius and cuts no relief",
     "edges:object[], length?:number, length_expr?:string, "
     "kind?:'closed'|'open', gap?:number, gap_expr?:string, "
     "outside?:bool, offset_start?:number, offset_start_expr?:string, "
     "offset_end?:number, offset_end_expr?:string"},
    {"Jog", 112,
     "sketch_id (a sketch holding ONE line drawn on a panel face), height "
     "(+_expr) mm - face to face, angle_deg? (+_expr, (0, 90], default 90), "
     "flip? - which side of the line is carried up. Two opposing bends the "
     "full width of the panel; a height under what the two bends alone climb, "
     "(2R + t)(1 - cos angle), is refused",
     "sketch_id:int>=0, height?:number, height_expr?:string, "
     "angle_deg?:number, angle_deg_expr?:string, flip?:bool"},
    {"Fold", 236,
     "sketch_id (a sketch holding ONE line drawn on a flat panel face), "
     "angle_deg? (+_expr, (0, 180], default 90), radius_mm? (+_expr; omitted "
     "= the rules' bend radius), position?: centerline (default; the line is "
     "the crease the flat pattern draws) | bend_start (the side that stays "
     "keeps its tangent line on it) | bend_end, side?: left | right (of the "
     "line seen from the sketched face, walking from its first point to its "
     "second; omitted = resolved ONCE, when added, to the side that frees "
     "less of the sheet, and stored), side_at_mm? [x, y] - a point in the "
     "sketch's plane on the side that turns, stored as side (it decides over "
     "a side sent with it), reverse? - fold "
     "away from the sketched face. Where the panel's outline or a cut-out "
     "interrupts the line each stretch frees its own piece, so a tab cut on "
     "three sides inside a plate folds alone. Refused, naming the numbers: a "
     "line that does not cross or part the panel, a cut ending inside the "
     "bend zone, less than one thickness of sheet past the zone, a fold that "
     "runs into the sheet",
     "sketch_id:int>=0, angle_deg?:number, angle_deg_expr?:string, "
     "radius_mm?:number, radius_mm_expr?:string, "
     "position?:'centerline'|'bend_start'|'bend_end', "
     "side?:'left'|'right', side_at_mm?:number[], reverse?:bool"},
    {"CornerRelief", 113,
     "body_id, style?: circular (default) | rectangular, size? (+_expr) mm - "
     "radius or half-side, omitted = bend radius + thickness. Cuts a relief "
     "at EVERY corner where two bends of the body cross; three bends at one "
     "corner, or two at other than a right angle, are refused",
     "body_id:int>=0, style?:'circular'|'rectangular', size?:number, "
     "size_expr?:string"},
    {"NormalCut", 114,
     "sketch_id (a closed profile), body_id? (omitted = the body the "
     "profile lands on), regions? - cut through a SHEET normal to it wherever "
     "the profile lands along the sketch's normal: square to a panel, "
     "radially through a bend. Use it rather than an extrude cut on sheet: "
     "an extrude cut goes straight along the sketch normal and comes out "
     "slanted to the metal on a bend or a leaning wall",
     "sketch_id:int>=0, body_id?:int>=0, regions?:any[]"},
    {"Opening", 283,
     "owner {assembly}, body_id, key, cuts [{plane {origin, normal, x_dir}, "
     "depth_mm, openings [ids], loops [{circle {center, radius} | points "
     "[[u, v], ...]}]}] - the openings an assembly cuts through one body "
     "where something passes (docs/assemblies/routing.md#openings). "
     "WRITTEN by the assembly's solve (add_opening), never by hand: adding, "
     "editing or removing one is refused naming the opening",
     "owner:object, body_id:int>=0, key:int>=0, cuts:object[]"},
    {"Import", 1,
     "path (STEP/IGES/STL/OBJ/PLY/glTF/BREP file); units?: the length unit "
     "an STL, OBJ, PLY or BREP was drawn in — mm (default), cm, m, in — "
     "since none of them carries one (a metre mesh read as mm is 1000x too "
     "small); refused on STEP and IGES, which declare their own, and on "
     "glTF (.glb, .gltf), which is metres by its specification and read as "
     "mm; keep_origin?: the import is "
     "CENTRED on its combined bounding box by default — pass true to keep "
     "the file's own coordinates, which is what a neighbour part, a fixture "
     "in a shared frame, or a re-import of your own export needs. The "
     "applied shift is reported as `recentred_by`. up_axis?: which axis OF "
     "THE FILE is up — auto (default: from the header; a SolidWorks STEP is "
     "+y, a glTF always +y), none, +x, -x, +y, -y, -z — and turn_deg?: a turn "
     "about world Z "
     "after it; the reply's `up_axis` says what was applied and why. "
     "representation?: what an STL, OBJ, PLY or glTF becomes -- recognize (the "
     "holes, "
     "flats, cones and spheres its triangles were made from, rebuilt as true "
     "faces: a hole has a diameter and an axis), facets (a face per "
     "triangle), mesh (a mesh body: the triangles kept as they are, "
     "measured, sectioned and exported, refused by B-Rep features; for a "
     "scan or a sculpt) or auto (recognize a mechanical mesh, keep an "
     "organic one or one past the recognition limit a mesh body); absent = "
     "the user's mesh_representation preference for a new import (auto by "
     "default), facets in a saved one. min_sides?: with recognize or auto, "
     "the fewest sides a ring of facets has to be round (default 12, 5 to "
     "1024: a 6-sided nut trap stays flats; 5 takes OpenSCAD's pentagon "
     "holes). The reply's `representation` says what was chosen and why, "
     "and `recognition` lists what was found, the polygons left flat and, "
     "if the rebuild failed a check, why it was kept as facets "
     "(docs/interchange/README.md#mesh-bodies). placement?: {translate_mm?: "
     "[x, y, z], rotate_deg?: [x, y, z] (about the world axes, X then Y then "
     "Z)} and scale?: a factor > 0 (default 1), applied after the up axis "
     "and the centring: scaled about the origin, turned, moved; align_import "
     "writes both from a floor, three points, the principal axes or a known "
     "distance (docs/interchange/README.md#placing-an-import); placement "
     "also takes rotate_axis: [x, y, z] with rotate_angle_deg, or x_axis "
     "and z_axis: [x, y, z] (where the file's X and Z go), saved as "
     "rotate_deg. split_shells?: true makes each open shell or loose face of "
     "a surfaces-only product a body of its own (default false: one body a "
     "product). stored: written by the app, the document asset holding a "
     "copy of the file, which the import builds from when `path` is gone "
     "(docs/interchange/README.md#the-file-is-kept-in-the-document). ONE "
     "body is named after the feature (rename the feature to rename it); "
     "several after their products",
     "path:string, units?:'mm'|'cm'|'m'|'in', keep_origin?:bool, "
     "color?:any, up_axis?:'auto'|'none'|'+x'|'-x'|'+y'|'-y'|'-z', "
     "turn_deg?:number, "
     "representation?:'facets'|'recognize'|'mesh'|'auto', "
     "min_sides?:int, placement?:any, scale?:number, split_shells?:bool, "
     "stored?:string"},
    {"Derived", 84,
     "source_part (a part slot id), configuration?: the source's "
     "configuration to copy, an id (or its name, which add_feature resolves) "
     "-- absent = whichever the source has active; bodies?: [created_by ids] "
     "and/or "
     "body_names?: [names] (both absent = all of the source's bodies; the "
     "names are what get_state shows, and are the only way to pick from the "
     "hundreds one Import creates), placement?: {position [x,y,z], orientation "
     "[x,y,z,w]}, reference?: true (a ghost to draw on — absent from mass, "
     "BOM, export, CAM and booleans) | false (an ordinary body of this "
     "part); sketches?: [source sketch ids] and/or sketch_names?: [names] "
     "-- copy those sketches (a Derived that names a sketch copies only the "
     "bodies it names too); a sketch of this part stands on a copied one "
     "with plane_ref = this feature's id (+ plane_ref_sketch) and projects "
     "its entities with project_geometry {sketch_id, feature_id, element: "
     "\"<this id>/<sketch id>/<entity id>\", kind: edge}; follow?: true "
     "(default: retaken at the gates -- a tab shown, an RPC that reads "
     "geometry, a save or export -- reported as `links_updated`) | false "
     "(kept as taken until update_derived). A COPY of another part's "
     "bodies and sketches; regeneration reads the snapshot, never the "
     "source, and get_state reports `stale` when the source has moved "
     "(docs/modeling/derived.md)",
     "source_part:int>=0, configuration?:int|string, bodies?:int[], "
     "body_names?:string[], sketches?:int[], sketch_names?:string[], "
     "follow?:bool, placement?:object, reference?:bool, "
     "snapshot?:any, source_name?:string"},
    {"Template", 161,
     "template (a name in the project's library: list_templates), "
     "parameters {name: value} — EVERY parameter the template declares, "
     "none filled in: a length or angle as a number (mm, degrees) or an "
     "expression string, a count a whole number, a string, a reference in "
     "the `on` form — and on: what it stands on, \"Top\"|\"Front\"|"
     "\"Right\", {feature_id, element} (a planar face) or {feature_id} (a "
     "DatumPlane, Sketch or Frame). ONE feature that expands into the "
     "template's features at every regeneration, in its own namespace: "
     "their faces are named under ids of its own. Carries the definition "
     "it expanded; get_state says template_changed when the library's "
     "differs (update_template_instances). unlink_template turns it into "
     "plain features (docs/modeling/templates.md)",
     "template:string, parameters?:object, on?:string|object, "
     "definition?:object, ids?:any[], revision?:int"},
    {"DatumPlane", 1,
     "kind: offset|angled|through_points|from_fit; offset and angled take "
     "base_plane: xy|xz|yz or parent_id; offset: offset (+_expr), flip?; "
     "angled: axis {kind: x|y|z|sketch_line|datum_axis|custom}, the same as "
     "Revolve's, angle_deg (+_expr); through_points: points [[x,y,z] x3] "
     "(mm), each point [x,y,z] or {frame: <id of an earlier Frame of the "
     "part, or its name>} -- that Frame's origin, followed as it moves "
     "(docs/modeling/README.md#datums-on-datums); collinear or coincident "
     "points are refused naming them; from_fit: fit {body_id (the feature "
     "whose body it fits), "
     "point_mm [x,y,z] on it, kind: plane, tolerance_mm? (default the "
     "scan's own noise)} -- a plane refitted to the triangles round the "
     "point every regeneration, so it follows a re-scan "
     "(docs/modeling/README.md#datums-on-a-scan; fit_primitive previews it)",
     "kind:'offset'|'angled'|'through_points'|'from_fit', "
     "base_plane?:'xy'|'xz'|'yz', parent_id?:int>=0|string, offset?:number, "
     "offset_expr?:string, flip?:bool, axis?:object, angle_deg?:number, "
     "angle_expr?:string, points?:any[], points_expr?:any[], "
     "fit?:object"},
    {"Revolve", 1,
     "sketch_id, axis {kind: x|y|z (world axes THROUGH THE WORLD ORIGIN)|"
     "sketch_line {sketch_id, entity_id}|datum_axis {datum_axis_id}|custom "
     "{origin: [x,y,z] mm, direction: [x,y,z]}} — the axis must lie in the "
     "sketch plane; custom is the one to use for a turned feature off the "
     "origin — angle_deg "
     "(+_expr), mode: new_body|add|cut, symmetric?, reversed?. Positive "
     "angles sweep RIGHT-HANDED about the axis direction starting from the "
     "sketch position (about +x, a point at +z rotates toward -y) — confirm "
     "partial-sweep orientation from the digest bbox, not a render tile",
     "sketch_id:int>=0, axis:object, angle_deg?:number, "
     "angle_expr?:string, mode?:'new_body'|'add'|'cut', reversed?:bool, "
     "symmetric?:bool, regions?:any[]"},
    {"DatumAxis", 1,
     "kind: two_points (points [[x,y,z] x2] mm, each [x,y,z] or {frame: "
     "<an earlier Frame's id or name>}, its origin, followed as it moves; "
     "coincident points are refused)|sketch_line (sketch_id, "
     "entity_id)|global_x|global_y|global_z|from_fit (fit {body_id, point_mm "
     "[x,y,z], kind: cylinder|cone|torus, tolerance_mm?}: the axis of the "
     "cylinder, cone or torus refitted round the point every regeneration "
     "-- a cylinder's and a torus's sense has its largest component "
     "positive, a cone's points from the apex, which is its origin; a "
     "torus's origin is its centre; "
     "docs/modeling/README.md#datums-on-a-scan)",
     "kind:'two_points'|'sketch_line'|'global_x'|'global_y'|'global_z'|"
     "'from_fit', points?:any[], points_expr?:any[], sketch_id?:int>=0, "
     "entity_id?:int>=0, "
     "fit?:object"},
    {"Frame", 86,
     "kind: explicit|from_element|offset|through — a NAMED datum frame "
     "(origin + "
     "axes) that mates anchor to by name ({occurrence, frame: <id|name>}) "
     "and `frame` reports. explicit: origin [x,y,z] (+origin_expr "
     "[sx,sy,sz]), z_axis, x_axis. from_element: elements [{feature_id, "
     "element}] — ONE planar face (centroid + normal), cylindrical face or "
     "circular edge (centre + axis), or SEVERAL circular ones = a bolt "
     "circle (centre of the pattern, X toward the first hole); flip? "
     "negates Z. offset: parent_id (a Frame, id or name; 0 = the part origin), "
     "offset "
     "[x,y,z] (+offset_expr), rotation_deg [rx,ry,rz] (+rotation_expr), "
     "applied as parent · T · Rx · Ry · Rz. through: origin, toward and "
     "beside?, each a POINT -- [x,y,z] (+<key>_expr [sx,sy,sz]) or {frame: "
     "<an earlier Frame's id or name>}, that Frame's origin: Z aims from "
     "origin at toward, X toward beside's side of the XZ plane (without "
     "beside, a fixed perpendicular); it follows any of them as they move. "
     "Coincident or collinear points are refused naming them "
     "(docs/modeling/README.md#datums-on-datums). route? {bore_mm, stub_mm?, "
     "internal_mm?}, each with its _expr: what a route passing through it "
     "reads -- the hole the "
     "run goes through, the straight it keeps before it may bend, the "
     "length inside a connector (docs/assemblies/routing.md#route-points)",
     "kind:'explicit'|'from_element'|'offset'|'through', "
     "origin?:number[]|object, origin_expr?:string[], toward?:number[]|object, "
     "toward_expr?:string[], beside?:number[]|object, beside_expr?:string[], "
     "z_axis?:number[], x_axis?:number[], "
     "elements?:object[], parent_id?:int>=0|string|object, offset?:number[], "
     "offset_expr?:string[], rotation_deg?:number[], flip?:bool, "
     "route?:object"},
    {"Curve3D", 42,
     "kind: fit_spline|control_poly|bent_path|hermite|helix; points "
     "[[x,y,z]...], each point [x,y,z] or {frame: <an earlier Frame's id or "
     "name>}, that Frame's origin, followed as it moves "
     "(docs/modeling/README.md#datums-on-datums), "
     "degree?, closed?; bent_path: points are the CORNERS in order and "
     "radius (+_expr) is REQUIRED — the former the tube is bent round, to "
     "its centreline, built line-arc-line; helix: origin, axis, radius "
     "(+_expr), pitch (+_expr), turns (+_expr), left_handed?, start_deg? "
     "(+_expr): where it starts round the axis, degrees right-handed about "
     "`axis` from the reference direction — +X for a +Z axis, -X for -Z, +Z "
     "for +X or +Y, -Z for -X or -Y (in general OpenCASCADE's gp_Ax3 "
     "choice). The helix then winds right-handed (or left) from there; "
     "hermite (v261, what a hose or cable route writes): points and "
     "`tangents`, two per piece (its start's and its end's, scaled, mm), "
     "each piece that Hermite span, built as arcs within 0.1 mm of it, a "
     "straight when both are zero",
     "kind:'fit_spline'|'control_poly'|'bent_path'|'hermite'|'helix', "
     "points?:any[], points_expr?:any[], degree?:int, "
     "degree_expr?:string, closed?:bool, radius?:number, "
     "radius_expr?:string, origin?:number[], origin_expr?:string[], "
     "axis?:number[], "
     "pitch?:number, pitch_expr?:string, turns?:number, "
     "turns_expr?:string, left_handed?:bool, start_deg?:number, "
     "start_deg_expr?:string, tangents?:any[]"},
    {"Boolean", 1,
     "target_id, tool_id (body created_by ids), op: "
     "union|subtract|intersect. The result is a body of THIS feature's: "
     "its created_by is the Boolean's id, so a later Boolean on it names "
     "this one as its target_id (the old id is consumed)",
     "target_id:int>=0, tool_id:int>=0, "
     "op?:'union'|'subtract'|'intersect'"},
    {"Cradle", 211,
     "target_id (the block's created_by), tool_id (the scan's: a mesh body, "
     "open or closed, or a B-Rep): the block less the scan grown by "
     "clearance_mm (+_expr; unset = the print process's gap a side, refused "
     "without one) and swept along direction [x, y, z] (default [0, 0, -1], "
     "the way the object moves in) so it lifts out; sweep: false keeps the "
     "undercuts (a snap-in grip); resolution_mm (+_expr; default half the "
     "clearance, coarsened to the cost budget, refused past the clearance). "
     "The block becomes a mesh body; the scan stays. Builds off the frame; "
     "refused past the cost budget, naming the resolution or triangle count "
     "that fits",
     "target_id:int>=0, tool_id:int>=0, clearance_mm?:number, "
     "clearance_mm_expr?:string, direction?:number[3], "
     "direction_expr?:string[], sweep?:bool, "
     "resolution_mm?:number, resolution_mm_expr?:string"},
    {"SweptVolume", 287,
     "assembly (an assembly slot id), studies (its motion study ids: the "
     "union of their runs), of (occurrence ids or id chains \"2/17\": what "
     "moves), frame? (an occurrence id or chain: every pose is taken "
     "relative to it, so the sweep of a crank in its housing's frame is the "
     "space the housing must leave free; absent = the assembly's frame), "
     "clearance_mm? (+_expr; default 0, the swept surface itself: the "
     "envelope grown by it), resolution_mm? (+_expr; default a hundredth "
     "of the envelope's box diagonal; refused past the memory bound, naming "
     "the one that fits), reference? (default true: drawn and measured, "
     "left out of mass, BOM, FEM and export). One mesh body: the space the "
     "occurrences pass through over the runs, poses added along the screw "
     "between samples until no point moves more than a cell. The motion is "
     "a snapshot taken at the gates, which run a study whose stored result "
     "is not current; regeneration reads the snapshot, never the assembly. "
     "Builds off the frame (docs/assemblies/README.md#swept-volumes)",
     "assembly:int>=0, studies:int[], of:any[], frame?:int|string, "
     "clearance_mm?:number, clearance_mm_expr?:string, "
     "resolution_mm?:number, resolution_mm_expr?:string, reference?:bool, "
     "snapshot?:any"},
    {"ConvexHull", 277,
     "sources (feature ids: bodies of the part including Derived and "
     "reference bodies, sketches with points, or Frames whose origins are "
     "used), reference? (true: make a reference body envelope instead of a "
     "solid), deflection_mm? (+_expr; curved surface tessellation "
     "deflection, mm, defaulting from the sources' box). Faces are named "
     "<id>/h<k> in normal order",
     "sources:int[], reference?:bool, deflection_mm?:number>0, "
     "deflection_mm_expr?:string"},
    {"Split", 39,
     "body_id, knife: \"plane\" (default) with datum_id or base_plane, "
     "offset (+_expr); or \"face\" with face {feature_id, element}",
     "body_id:int>=0, knife?:'plane'|'face', datum_id?:int>=0|string, "
     "base_plane?:'xy'|'xz'|'yz', offset?:number, offset_expr?:string, "
     "face?:object"},
    {"Refine", 47, "body_id (heals/simplifies the B-Rep)", "body_id:int>=0"},
    {"Fillet", 17,
     "edges [{feature_id, element}] or ONE query {made_by, circular, ..., "
     "expected_count} resolved to names when added, radius (+_expr)",
     "edges:object[]|object, radius?:number, radius_expr?:string"},
    {"Chamfer", 17,
     "edges [{feature_id, element}] or ONE query {..., expected_count} "
     "resolved to names when added, radius (+_expr) = setback distance",
     "edges:object[]|object, radius?:number, radius_expr?:string"},
    {"Shell", 20,
     "body_id (the body's created_by), open_faces [{feature_id, element}] "
     "or ONE face query {made_by, role: end_cap, ..., expected_count} "
     "resolved to names when added, "
     "thickness (+_expr) mm — the wall, grown inward",
     "body_id:int>=0, thickness?:number, thickness_expr?:string, "
     "open_faces?:object[]|object"},
    {"Loft", 20,
     "sketch_ids [id...] (section order; each section's outer loop -- one "
     "with an inner loop is refused), mode, path_id? (a spine the sections "
     "are carried along: a sketch or a curve), guide_id?",
     "sketch_ids:int[], mode?:'new_body'|'add'|'cut', path_id?:int>=0, "
     "guide_id?:int>=0"},
    {"Sweep", 20,
     "profile_id (sketch; its inner loops are swept and cut, so a ring "
     "sweeps as a ring), path_id (sketch or curve), mode, "
     "guide_id?, frame?",
     "profile_id:int>=0, path_id:int>=0, mode?:'new_body'|'add'|'cut', "
     "guide_id?:int>=0, frame?:string"},
    {"Pipe", 43,
     "path_id (curve), outer_diameter (+_expr), wall_thickness "
     "(+_expr), mode",
     "path_id:int>=0, outer_diameter?:number, "
     "outer_diameter_expr?:string, wall_thickness?:number, "
     "wall_thickness_expr?:string, mode?:'new_body'|'add'|'cut'"},
    {"Rib", 36,
     "sketch_id (open profile), thickness (+_expr), flip?, body_id? (the body "
     "it joins; default the nearest one the rib's slab overlaps, else the "
     "newest)",
     "sketch_id:int>=0, thickness?:number, thickness_expr?:string, "
     "flip?:bool, body_id?:int>=0"},
    {"Thread", 36,
     "face {feature_id, element} (cylindrical), designation: ISO metric "
     "(\"M8\", \"M8x1\") or unified (\"3/8-16 UNC\", \"#10-32 UNF\"), "
     "optionally with a class suffix (\"M8-6g\", \"3/8-16 UNC-2B\"); one "
     "naming a series the tables lack is refused, other text is a custom "
     "thread; pitch (mm): a custom thread's own, required; a table "
     "designation's is the row's, omitted or given as exactly that -- "
     "another is refused naming the row's (and the fine row that has it: "
     "M8 with pitch 1 is refused for M8x1); thread_class? (6g/6H..., 1A-3A "
     "external, 1B-3B internal); length (mm, +_expr; 0 = the whole face); "
     "modeled? (cut the real helical groove; a failure keeps the "
     "body); hand?: right|left (default right); flank_angle_deg? (half the "
     "thread angle, degrees from the plane normal to the axis: 30 = the "
     "ISO/UTS 60-degree profile, the only one a table designation takes; a "
     "custom thread 15-60, and 45 prints with no flank past 45 degrees of "
     "overhang); allow_engagement?, minimum_engagement? (mm)",
     "face:object, designation?:string, pitch?:number, "
     "pitch_expr?:string, flank_angle_deg_expr?:string, "
     "minimum_engagement_expr?:string, "
     "thread_class?:string, length?:number, length_expr?:string, "
     "modeled?:bool, hand?:'right'|'left', flank_angle_deg?:number, "
     "allow_engagement?:bool, minimum_engagement?:number"},
    {"Hole", 21,
     "hole_kind: simple|counterbore|countersink, sketch_id (centres: its "
     "points and its circles' centres, so a projected hole edge places a hole; "
     "drills along -plane normal) or pattern (a HolePattern's id: drills "
     "each of its holes along its joint frame's -Z, its faces named by the "
     "pattern's hole ids; one of the two), diameter (+_expr), depth (+_expr), "
     "through?, cb_diameter?, cb_depth?, cs_diameter?, cs_depth?; "
     "fit?: {thread: \"M6\", kind: close|normal|loose|tapped, pitch?} — what "
     "the hole is FOR, which DERIVES the diameter (6.6 for an M6 normal "
     "clearance, 5.0 tapped) and is what a drawing callout and a fastener "
     "check read; on a pattern with a thread, fit: {kind} takes the "
     "pattern's thread and a different fit.thread is refused. A TAPPED fit "
     "also threads the bore it cuts, so a screw in "
     "it engages instead of reading as interference "
     "(docs/modeling/holes-and-threads.md#hole); drill_point_deg? (a blind "
     "floor's point, included angle 30-180; absent = 118 with a fit, a "
     "jobber drill's, else flat); thread_depth? (mm, +_expr; a tapped fit's "
     "thread from the mouth; absent = the depth less 3 pitches, a tap's "
     "lead, or the whole bore when through); printed?: "
     "round|teardrop|teardrop_flat (a hole across the print direction: its "
     "roof raised to a 45-degree point up the part's print direction, or "
     "to a flat on the round's top no wider than the process bridges; "
     "refused on an unprinted part, on a hole within 45 degrees of the "
     "print direction, and with a countersink; "
     "docs/modeling/holes-and-threads.md#printed-holes)",
     "sketch_id?:int>=0, pattern?:int>=0, "
     "hole_kind?:'simple'|'counterbore'|'countersink', "
     "diameter?:number, diameter_expr?:string, depth?:number, "
     "depth_expr?:string, through?:bool, cb_diameter?:number, "
     "cb_diameter_expr?:string, cb_depth?:number, cb_depth_expr?:string, "
     "cs_diameter?:number, cs_diameter_expr?:string, cs_depth?:number, "
     "cs_depth_expr?:string, drill_point_deg?:number, "
     "drill_point_deg_expr?:string, thread_depth?:number, "
     "thread_depth_expr?:string, fit?:object, "
     "printed?:'round'|'teardrop'|'teardrop_flat'"},
    {"HolePattern", 270,
     "a joint's hole layout, reference geometry that cuts nothing "
     "(docs/modeling/holes-and-threads.md#hole-patterns): anchor {face: "
     "{feature_id, element}} (a FLAT face; its joint frame is a joint "
     "mate's on that face: the part origin projected onto it, X the face's "
     "in-plane axis, Z out of the part) or {frame: id or name} (a Frame, "
     "DatumPlane or DatumAxis, its own axes); origin_mm? [u, v] and "
     "rotation_deg? (each +_expr) move and turn the pattern on the anchor; "
     "the holes, one of: sketch_id (a sketch ON the anchor: its points and "
     "its circles' and arcs' centres, ids the entities') or points_mm [[u, "
     "v], ...] in the joint frame (+points_mm_expr [[su, sv], ...]; ids "
     "0, 1, ...); thread? (\"M5\": the fastener the joint is for, refused "
     "when the clearance table lacks it). Two centres on one point, or none, "
     "are refused. A Hole with `pattern` drills it; get_state's row gives "
     "`holes` [{id, position, axis}] in part coordinates (axis = the joint "
     "frame's Z) and `joint_frame`. A Pattern or Mirror of it is refused. "
     "A COPY of another part's pattern (v271) gives source {part, pattern} "
     "in place of the holes and thread (refused beside them): its own "
     "anchor, origin_mm and rotation_deg (both REQUIRED on a face), facing "
     "'opposed' (two faces touching; a face anchor is always this) | 'same' "
     "(both parts carry one Frame) -- REQUIRED on a Frame anchor; follow? "
     "(default true: retaken at the gates as a Derived is, reported as "
     "`links_updated`). The handler takes the snapshot, the source's holes "
     "in ITS joint frame; the copy lays them into this part's joint frame "
     "with v negated, so the two frames brought face to face put every hole "
     "on its hole. get_state reports `stale` as for a Derived "
     "(docs/modeling/holes-and-threads.md#a-copy-from-another-part)",
     "anchor:object, origin_mm?:number[], origin_mm_expr?:string[], "
     "rotation_deg?:number, rotation_deg_expr?:string, sketch_id?:int>=0, "
     "points_mm?:any[], points_mm_expr?:any[], thread?:string, "
     "source?:object, source_name?:string, facing?:'opposed'|'same', "
     "follow?:bool, snapshot?:any"},
    {"DeleteFace", 192,
     "body_id (the body's created_by), faces [{feature_id, element}] on it: "
     "removed, and the gap healed by extending the faces around it (a hole "
     "fills, a boss levels, a fillet or chamfer gives back its edge); a set "
     "the faces around cannot close over is refused naming them",
     "body_id:int>=0, faces:object[]"},
    {"OffsetFace", 192,
     "body_id, faces [{feature_id, element}], distance_mm (+_expr): each face "
     "moved along its own normal, + outward (adds material); its neighbours "
     "follow along their own surfaces (a cylinder changes radius). Refused: "
     "an inward offset through the body, a face whose tangent neighbour (a "
     "fillet) is not offset with it",
     "body_id:int>=0, faces:object[], distance_mm?:number, "
     "distance_mm_expr?:string"},
    {"MoveFace", 192,
     "body_id, faces [{feature_id, element}] forming one feature (a hole, "
     "boss, pocket, slot), moved rigidly: translate_mm [x, y, z] (+_expr "
     "each), rotate_deg (+_expr) about axis (Revolve's {kind: x|y|z|"
     "sketch_line|datum_axis|custom}), rotated first; the body closes behind "
     "it. Refused: a move out of the body, a face that does not lift out "
     "(Offset Face moves those), a slide that changes nothing",
     "body_id:int>=0, faces:object[], translate_mm?:number[3], "
     "translate_mm_expr?:string[3], rotate_deg?:number, "
     "rotate_deg_expr?:string, axis?:object"},
    {"ReplaceFace", 192,
     "body_id, face {feature_id, element}, target: {kind: \"plane\", "
     "base_plane: xy|xz|yz or datum_id} | {kind: \"sketch\", sketch_id} | "
     "{kind: \"face\", face {feature_id, element}} (any body's face; its "
     "whole surface): the face put onto the target, its neighbours extended "
     "or trimmed along their own surfaces to meet it",
     "body_id:int>=0, face:object, target:object"},
    {"Draft", 22,
     "faces [{feature_id, element}] or ONE face query {..., "
     "expected_count} resolved to names when added, angle_deg (+_expr), "
     "neutral_plane, body_id?",
     "faces:object[]|object, angle_deg?:number, angle_expr?:string, "
     "neutral_plane?:string, body_id?:int>=0"},
    {"Cope", 119,
     "member_id (the member being cut); against: [ids whose SIDE it lands "
     "on] cut with their OUTER solid, a fishmouth; mitre: [ids it meets END "
     "TO END] cut on the plane bisecting the two, which is what a corner "
     "wants - there is no round side to fishmouth against. Which a joint "
     "wants is TOPOLOGY the caller holds: members are drawn LONG past their "
     "nodes (a plane through the very end of a tube shaves a wedge instead "
     "of mitring it), and once they are, a corner and a tee look alike. "
     "Every neighbour SURVIVES either cut. gap (+_expr): a cope opens on the "
     "radius, a mitre moves its plane back along the member",
     "member_id:int>=0, against?:int[], mitre?:int[], gap?:number, "
     "gap_expr?:string"},
    {"Pattern", 1,
     "kind: linear|circular|mirror, source_id (feature to repeat); linear and "
     "circular: axis, count (+_expr), then linear: spacing (+_expr) mm, "
     "circular: angle_deg (+_expr), the STEP between instances (six round a "
     "circle is 60; one that lands every copy on the seed is refused); "
     "mirror: the plane, base_plane: xy|xz|yz "
     "or parent_id (a datum plane); a mirror KEEPS its seeds and adds "
     "'<body> #m' beside each (faces '#m'; fused into the seed's body "
     "where they touch), and takes source_id, sources (several ids) or "
     "all_bodies: true. axis is the same {kind: x|y|z|"
     "sketch_line|datum_axis|custom} as Revolve's",
     "kind:'linear'|'circular'|'mirror', source_id?:int>=0, "
     "sources?:int[], all_bodies?:bool, "
     "parent_id?:int>=0|string, count?:int, count_expr?:string, "
     "spacing?:number, spacing_expr?:string, angle_deg?:number, "
     "angle_expr?:string, base_plane?:'xy'|'xz'|'yz', axis?:object"},
};
std::span<const FeatureTypeInfo> FeatureTypes() { return kFeatureTypes; }

// AUTHORITATIVE, like kFeatureTypes: EntityFromJson refuses a type with no
// row here before it reaches the dispatch chain, so an entity cannot arrive
// undocumented. It used to be a bare name list, which meant `describe` named
// every type and described none of their fields.
//
// Angles say their unit. `arc` and `ellipse` take either spelling and refuse
// both at once, the same bargain `set_mate` struck with rotation/rotation_deg
// after 60-read-as-radians was diagnosed as a loop-solver branch bug twice.
static constexpr SketchEntityInfo kSketchEntityTypes[] = {
    {"point", 1, "p [x,y] (+_expr: x, y)"},
    {"line", 1, "a [x,y], b [x,y] (+_expr: ax, ay, bx, by)"},
    {"circle", 1, "center [x,y], radius (+_expr: cx, cy, r)"},
    {"arc", 1,
     "center [x,y], radius, and EITHER start_angle + end_angle in RADIANS OR "
     "start_angle_deg + end_angle_deg in degrees — not both. Measured from "
     "+U toward +V. A sweep of more than one full turn is refused (it is a "
     "circle, not an arc), which is what catches degrees passed as radians. "
     "get_state reports the radian pair (+_expr: cx, cy, r)"},
    {"ellipse", 9,
     "center [x,y], r_major >= r_minor > 0, and EITHER rotation in RADIANS "
     "OR rotation_deg in degrees — not both. which 0 = centre, 3/4 = the "
     "major-axis ends, 5/6 = the minor-axis ends: a radius is a `distance` "
     "from 0 to 3 or 5, and horizontal/vertical on the ellipse levels its "
     "major axis"},
    {"ellipse_arc", 46,
     "center [x,y], r_major >= r_minor > 0, rotation (RADIANS) or "
     "rotation_deg; start_param, end_param — the ellipse PARAMETER t in "
     "(r_major·cos t, r_minor·sin t), which is not the angle from the centre "
     "unless the ellipse is a circle, so it has no _deg twin. which 0 = "
     "centre, 1/2 = start/end, 3..6 = the axis ends as for ellipse"},
    {"spline", 40,
     "poles [[x,y], ...], degree? (default 3), knots? (the full knot "
     "vector: poles + degree + 1 numbers, non-decreasing, the first and "
     "last degree + 1 each equal, no interior value more than degree "
     "times; absent = clamped-uniform). which k = pole k; the first "
     "and last poles are the curve's ends, and equal ones close it"},
    // Not an entity the sketch keeps: FeatureFromJson expands it, so it is
    // here to be documented and get_state never reports one.
    {"rect", 1,
     "c1 [x,y], c2 [x,y] — opposite corners of an axis-aligned rectangle; "
     "construction? applies to all four sides. A convenience, not an "
     "entity: it expands into FOUR line entities plus their corner "
     "coincident, two horizontal and two vertical constraints, so each side "
     "is editable and trimmable and get_state reports lines. add_feature "
     "lists the four line ids at the END of entity_ids, after every non-rect "
     "entity's, in rect order. No _expr fields: to drive a corner from a "
     "variable, send the four lines with their _expr keys"},
    {"text", 137,
     "text (UTF-8, one line), height (the CAP height, mm), anchor [x,y], "
     "font? (sans = outline, the default; hershey = single stroke, for "
     "engraving: open curves, no profile), angle (RADIANS) or angle_deg "
     "(default 0), halign? (left|center|right), valign? "
     "(baseline|bottom|middle|top, from the font's metrics), spacing? (extra "
     "mm between characters). which 0 = anchor, 1..4 = the box corners "
     "(BL, BR, TR, TL). Picking one letter's region picks the label "
     "(+_expr: x, y, height, angle_deg, spacing)"},
};
std::span<const SketchEntityInfo> SketchEntityTypes() {
  return kSketchEntityTypes;
}

std::unique_ptr<Feature> FeatureFromJson(const json& j) {
  const std::string type = j.at("type").get<std::string>();
  const std::string name = j.at("name").get<std::string>();

  // kFeatureTypes is AUTHORITATIVE, not documentation that happens to sit
  // near the dispatch chain. The old arrangement was a comment asking two
  // lists to be kept in lockstep with nothing enforcing it, and a type that
  // gained a `type ==` branch but no table row would load and save perfectly
  // while being invisible to `describe` — the same shape as the CAM and
  // drawings gate lists that shipped with RPCs nobody could discover.
  //
  // Checking the table BEFORE the chain makes both directions of drift a
  // loud failure instead of a silent one: a branch without a row is
  // unreachable (its golden test fails on the next run), and a row without a
  // branch still falls through to the same error below.
  {
    bool known = false;
    for (const FeatureTypeInfo& info : kFeatureTypes) {
      if (type == info.type) {
        known = true;
        break;
      }
    }
    if (!known) {
      std::string accepted;
      for (const FeatureTypeInfo& info : kFeatureTypes)
        accepted += (accepted.empty() ? "" : ", ") + std::string(info.type);
      throw std::runtime_error("Unknown feature type: " + type +
                               ". Known types: " + accepted);
    }
  }

  // Every key a feature of this type may carry, in any format version: the
  // ones every feature has, and its type's own. An unknown one is refused,
  // naming these, rather than dropped
  // (docs/versioning/README.md#what-a-load-refuses).
  {
    static const std::map<std::string, std::vector<std::string_view>,
                          std::less<>>
        kTypeKeys = {
            {"Sketch",
             {"plane", "plane_ref", "plane_ref_sketch", "face_ref", "entities",
              "constraints", "derived_ops", "external", "images",
              "next_image_id", "traced",
              // ignored since ids are minted collision-resistantly; older
              // files still carry it
              "next_entity_id"}},
            {"Extrude",
             {"sketch_id", "distance", "distance_expr", "reversed", "mode",
              "end_mode", "distance2", "distance2_expr", "end_target",
              "regions", "twist_deg", "twist_expr", "herringbone", "taper_deg",
              "taper_expr", "thin", "bodies"}},
            {"Box",
             {"position", "position_expr", "width", "height", "depth",
              "width_expr", "height_expr", "depth_expr"}},
            {"Sphere", {"center", "center_expr", "radius", "radius_expr"}},
            {"Cylinder",
             {"center", "center_expr", "direction", "radius", "height",
              "radius_expr", "height_expr"}},
            {"Fastener",
             {"standard", "size", "length", "length_expr", "drive",
              "property_class"}},
            {"Bearing", {"designation"}},
            {"SphericalBearing", {"designation"}},
            {"RodEnd", {"designation"}},
            {"SphericalInnerRing", {"designation"}},
            {"RetainingRing", {"standard", "size", "size_expr"}},
            {"HoseClamp", {"size", "clamp_d_mm", "clamp_d_mm_expr"}},
            {"RetainingRingGroove",
             {"face", "from", "offset", "offset_expr", "standard"}},
            {"SnapHook",
             {"face",
              "at_mm",
              "toward",
              "length_mm",
              "length_mm_expr",
              "thickness_mm",
              "thickness_mm_expr",
              "tip_thickness_mm",
              "tip_thickness_mm_expr",
              "width_mm",
              "width_mm_expr",
              "undercut_mm",
              "undercut_mm_expr",
              "lip_mm",
              "lip_mm_expr",
              "root_radius_mm",
              "root_radius_mm_expr",
              "catch_thickness_mm",
              "catch_thickness_mm_expr",
              "insertion_deg",
              "insertion_deg_expr",
              "retention_deg",
              "retention_deg_expr",
              "design_factor",
              "design_factor_expr",
              "friction",
              "friction_expr"}},
            {"Import",
             {"path", "keep_origin", "units", "color", "up_axis", "turn_deg",
              "turn_deg_expr", "placement", "scale", "scale_expr",
              "representation", "min_sides", "stored", "split_shells"}},
            {"DeleteFace", {"body_id", "faces"}},
            {"OffsetFace",
             {"body_id", "faces", "distance_mm", "distance_mm_expr"}},
            {"MoveFace",
             {"body_id", "faces", "translate_mm", "translate_mm_expr",
              "rotate_deg", "rotate_deg_expr", "axis"}},
            {"ReplaceFace", {"body_id", "face", "target"}},
            {"Template",
             {"template", "revision", "on", "parameters", "ids", "definition"}},
            {"Derived",
             {"source_part", "source_name", "configuration", "bodies",
              "body_names", "sketches", "sketch_names", "follow", "placement",
              "reference", "snapshot"}},
            {"DatumPlane",
             {"kind", "parent_id", "base_plane", "offset", "offset_expr",
              "flip", "axis", "angle_deg", "angle_expr", "points",
              "points_expr", "fit"}},
            {"Revolve",
             {"sketch_id", "axis", "angle_deg", "angle_expr", "symmetric",
              "reversed", "mode", "regions"}},
            {"DatumAxis",
             {"kind", "points", "points_expr", "sketch_id", "entity_id",
              "fit"}},
            {"Frame",
             {"kind", "origin", "origin_expr", "z_axis", "x_axis", "elements",
              "flip", "parent_id", "offset", "offset_expr", "rotation_deg",
              "rotation_expr", "toward", "toward_expr", "beside", "beside_expr",
              "route"}},
            {"Curve3D",
             {"kind", "points", "points_expr", "degree", "degree_expr",
              "closed", "radius", "radius_expr", "origin", "origin_expr",
              "axis", "pitch", "pitch_expr", "turns", "turns_expr",
              "left_handed", "start_deg", "start_deg_expr", "tangents"}},
            {"Boolean", {"target_id", "tool_id", "op"}},
            {"Cradle",
             {"target_id", "tool_id", "clearance_mm", "clearance_mm_expr",
              "direction", "direction_expr", "sweep", "resolution_mm",
              "resolution_mm_expr"}},
            {"ConvexHull",
             {"sources", "reference", "deflection_mm", "deflection_mm_expr"}},
            {"SweptVolume",
             {"assembly", "studies", "of", "frame", "clearance_mm",
              "clearance_mm_expr", "resolution_mm", "resolution_mm_expr",
              "reference", "snapshot"}},
            {"Split",
             {"body_id", "knife", "face", "datum_id", "base_plane", "offset",
              "offset_expr"}},
            {"Refine", {"body_id"}},
            {"Fillet", {"edges", "radius", "radius_expr"}},
            {"Chamfer", {"edges", "radius", "radius_expr"}},
            {"BaseFlange", {"sketch_id", "reversed", "regions"}},
            {"EdgeFlange",
             {"edges", "length", "length_expr", "angle_deg", "angle_deg_expr",
              "radius", "radius_expr", "position", "length_mode",
              "offset_start", "offset_start_expr", "offset_end",
              "offset_end_expr", "relief", "corners"}},
            {"FlatPattern", {"body_id", "fixed_face"}},
            {"Unfold", {"body_id", "fixed_face", "bends"}},
            {"Refold", {"unfold_id"}},
            {"Hem",
             {"edges", "length", "length_expr", "kind", "gap", "gap_expr",
              "outside", "offset_start", "offset_start_expr", "offset_end",
              "offset_end_expr"}},
            {"Jog",
             {"sketch_id", "height", "height_expr", "angle_deg",
              "angle_deg_expr", "flip"}},
            {"Fold",
             {"sketch_id", "angle_deg", "angle_deg_expr", "radius_mm",
              "radius_mm_expr", "position", "side", "side_at_mm", "reverse"}},
            {"CornerRelief", {"body_id", "style", "size", "size_expr"}},
            {"NormalCut", {"sketch_id", "body_id", "regions"}},
            {"Opening", {"owner", "body_id", "key", "cuts"}},
            {"Shell", {"body_id", "thickness", "thickness_expr", "open_faces"}},
            {"Loft", {"sketch_ids", "path_id", "guide_id", "mode"}},
            {"Sweep", {"profile_id", "path_id", "guide_id", "mode", "frame"}},
            {"Pipe",
             {"path_id", "outer_diameter", "outer_diameter_expr",
              "wall_thickness", "wall_thickness_expr", "mode"}},
            {"Rib",
             {"sketch_id", "thickness", "thickness_expr", "flip", "body_id"}},
            {"Thread",
             {"face", "designation", "pitch", "pitch_expr", "allow_engagement",
              "minimum_engagement", "minimum_engagement_expr", "thread_class",
              "length", "length_expr", "modeled", "hand", "flank_angle_deg",
              "flank_angle_deg_expr"}},
            {"CamProfile",
             {"face", "frame", "base_radius_mm", "base_radius_mm_expr",
              "width_mm", "width_mm_expr", "lift", "lift_expr", "segments",
              "follower", "turn", "body"}},
            {"Worm",
             {"face", "module", "module_expr", "starts", "starts_expr",
              "pressure_angle_deg", "pressure_angle_deg_expr", "hand",
              "backlash", "backlash_expr", "length", "length_expr"}},
            {"WormWheel",
             {"face", "module", "module_expr", "teeth", "teeth_expr", "starts",
              "starts_expr", "worm_diameter", "worm_diameter_expr",
              "pressure_angle_deg", "pressure_angle_deg_expr", "hand"}},
            {"HolePattern",
             {"anchor", "origin_mm", "origin_mm_expr", "rotation_deg",
              "rotation_deg_expr", "sketch_id", "points_mm", "points_mm_expr",
              "thread", "source", "source_name", "facing", "follow",
              "snapshot"}},
            {"Hole",
             {"sketch_id",
              "pattern",
              "hole_kind",
              "diameter",
              "diameter_expr",
              "fit",
              "depth",
              "depth_expr",
              "through",
              "drill_point_deg",
              "drill_point_deg_expr",
              "thread_depth",
              "thread_depth_expr",
              "printed",
              "cb_diameter",
              "cb_diameter_expr",
              "cb_depth",
              "cb_depth_expr",
              "cs_diameter",
              "cs_diameter_expr",
              "cs_depth",
              "cs_depth_expr"}},
            {"Draft",
             {"body_id", "angle_deg", "angle_expr", "neutral_plane", "faces"}},
            {"Pattern",
             {"kind", "source_id", "sources", "all_bodies", "parent_id",
              "base_plane", "axis", "count", "count_expr", "spacing",
              "spacing_expr", "angle_deg", "angle_expr"}},
            {"Cope", {"member_id", "against", "mitre", "gap", "gap_expr"}},
        };
    std::vector<std::string_view> accepted = {"type",
                                              "name",
                                              "id",
                                              "material",
                                              "mass_override",
                                              "appearance",
                                              "face_appearance",
                                              "suppressed"};
    const auto it = kTypeKeys.find(type);
    if (it == kTypeKeys.end())
      throw std::runtime_error("feature type '" + type +
                               "' has no row in FeatureFromJson's key table");
    accepted.insert(accepted.end(), it->second.begin(), it->second.end());
    readctx::RefuseUnknownKeys(j, accepted, type);
  }
  // An element field holding a query object: add_feature resolves one to
  // the names it matches before the spec gets here
  // (docs/modeling/README.md#selecting-by-query), so a file or a spec that
  // still holds one has skipped that step.
  const auto RefuseElementQuery = [](const json& fj, const std::string& t,
                                     const char* field) {
    if (fj.contains(field) && fj.at(field).is_object())
      throw std::runtime_error(
          t + "." + field +
          " holds a query: a query is resolved by add_feature or "
          "modify_feature; a stored feature names its elements "
          "[{feature_id, element}]");
  };
  // {feature_id, element}: a face, an edge, a fixed face.
  const auto refKeys = [](const json& rj, std::string_view what) {
    readctx::RefuseUnknownKeys(rj, {"feature_id", "element"}, what);
  };
  // A picked ref whose count the feature checks (v305): `pieces` too.
  const auto pickedRef = [](const json& rj, std::string_view what) {
    readctx::RefuseUnknownKeys(rj, {"feature_id", "element", "pieces"}, what);
    return ElementRef{rj.value("feature_id", uint64_t{0}),
                      rj.value("element", std::string{}), ReadPieces(rj, what)};
  };

  std::unique_ptr<Feature> out;
  if (type == "Sketch") {
    const json& pl = j.at("plane");
    readctx::RefuseUnknownKeys(pl, {"origin", "normal", "uAxis"},
                               "sketch plane");
    RequirePlaneFrame(Vec3FromJson(pl.at("normal")),
                      Vec3FromJson(pl.at("uAxis")), "sketch plane");
    SketchPlane plane(Vec3FromJson(pl.at("origin")),
                      Vec3FromJson(pl.at("normal")),
                      Vec3FromJson(pl.at("uAxis")));
    auto sk = std::make_unique<SketchFeature>(name, plane);
    // Pre-v5 rigid "rect" entities are expanded into four lines below. During
    // loading they occupy a placeholder slot (preserving order/indexing so the
    // pre-v4 index migration stays correct); their corners are remembered.
    struct LegacyRect {
      glm::dvec2 c1, c2;
      bool construction;
    };
    std::vector<LegacyRect> legacyRects;
    std::vector<size_t> rectSlots; // placeholder positions in sk->entities
    // v38 entity coordinate expressions, collected POSITIONALLY: RPC-sent
    // entities carry no id yet (the pre-v4 migration below stamps them), so
    // the exprs are re-keyed by the final stable id after that migration.
    std::vector<std::pair<size_t, std::map<std::string, std::string>>>
        pendingEntityExprs;
    std::vector<std::pair<size_t, uint32_t>> pendingFrom; // slot, from
    for (const auto& ej : j.value("entities", json::array())) {
      if (ej.value("type", "") == "rect") {
        readctx::RefuseUnknownKeys(ej,
                                   {"type", "id", "c1", "c2", "construction"},
                                   "sketch entity 'rect'");
        glm::dvec2 c1 = Vec2FromJson(ej.at("c1"));
        glm::dvec2 c2 = Vec2FromJson(ej.at("c2"));
        sketch::Entity ph =
            sketch::Line{c1, c2}; // placeholder, preserves order
        sketch::SetEntityId(ph, ej.value("id", uint32_t{0}));
        rectSlots.push_back(sk->entities.size());
        sk->entities.push_back(ph);
        // `construction` is accepted, so it is honoured on all four lines: it
        // used to be read and dropped, and a reference rectangle became a
        // profile every extrude of the sketch filled.
        legacyRects.push_back({c1, c2, ej.value("construction", false)});
      } else {
        // v305: what a split piece was cut from, checked below once every
        // entity is read.
        if (ej.contains("from")) {
          if (!readctx::IsWhole(ej.at("from")) ||
              ej.at("from").get<int64_t>() == 0)
            throw std::runtime_error("sketch '" + name +
                                     "': an entity's `from` is the id of "
                                     "the entity it was split from, got " +
                                     ej.at("from").dump());
          pendingFrom.emplace_back(sk->entities.size(),
                                   ej.at("from").get<uint32_t>());
        }
        sketch::Entity ent = EntityFromJson(ej.contains("from") ? [&] {
          json without = ej;
          without.erase("from");
          return without;
        }()
                                                                : ej);
        std::map<std::string, std::string> exprs;
        const std::vector<std::string> fields = sketch::EntityExprFields(ent);
        for (const std::string& field : fields) {
          const std::string expr = ReadExprText(ej, field);
          if (!expr.empty())
            exprs[field] = expr;
        }
        // An `_expr` key this entity kind does not have was DROPPED, so a
        // dimension written as a live variable silently became the literal
        // it happened to evaluate to: `generators/gear.py` sent
        // `radius_expr` (the field is `r_expr`) and advertised an adjustable
        // bore that was frozen. Refuse the key instead, naming the ones this
        // entity takes (docs/variables/README.md#concepts).
        for (auto it = ej.begin(); it != ej.end(); ++it) {
          const std::string& key = it.key();
          if (key.size() <= 5 || key.compare(key.size() - 5, 5, "_expr") != 0)
            continue;
          const std::string field = key.substr(0, key.size() - 5);
          if (std::find(fields.begin(), fields.end(), field) != fields.end())
            continue;
          std::string takes;
          for (const std::string& f : fields)
            takes += (takes.empty() ? "" : ", ") + f + "_expr";
          throw std::runtime_error(
              "sketch entity of type '" + ej.value("type", std::string{}) +
              "': no expression field '" + key + "'. It takes " +
              (takes.empty() ? std::string("none — its geometry is not "
                                           "expression-driven; use a "
                                           "dimensional constraint")
                             : takes));
        }
        if (!exprs.empty())
          pendingEntityExprs.emplace_back(sk->entities.size(),
                                          std::move(exprs));
        sk->entities.push_back(std::move(ent));
      }
    }
    for (const auto& cj : j.value("constraints", json::array())) {
      sk->constraints.push_back(ConstraintFromJson(cj));
    }
    // Migration: pre-v4 sketches carry no per-entity id (all 0) and their
    // constraints reference entity *indices*. Stamp stable ids in list order
    // and shift every index ref to the matching id (index i -> id i+1). Unused
    // refs (default {0,0}) become {1,0} but are never read for their kind.
    const bool legacy =
        !sk->entities.empty() && sketch::EntityId(sk->entities[0]) == 0;
    // A pre-v4 sketch has no ids at all; a later one has one on every
    // entity. One without among ones with lost it, and would be saved as
    // id 0, which nothing reads back.
    for (const auto& e : sk->entities)
      if ((sketch::EntityId(e) == 0) != legacy)
        throw std::runtime_error(
            "sketch '" + name +
            "': some entities have ids and some do not (pre-v4 sketches "
            "have none, later ones one on every entity)");
    if (legacy) {
      // The migration below drops a constraint on a rigid rect (a solver
      // no-op). One listed twice is damage, not two constraints, and every
      // copy would go with no word (a list grown to 100 000 of one).
      std::set<std::string> seenConstraints;
      for (const auto& cj : j.value("constraints", json::array()))
        if (!seenConstraints.insert(cj.dump()).second)
          throw std::runtime_error("sketch '" + name +
                                   "' (pre-v4) lists the constraint " +
                                   cj.dump() + " twice");
      for (size_t i = 0; i < sk->entities.size(); i++)
        sketch::SetEntityId(sk->entities[i], static_cast<uint32_t>(i + 1));
      for (auto& c : sk->constraints) {
        c.a.entity += 1;
        c.b.entity += 1;
      }
    }
    // No counter to advance any more: ids are minted collision-resistantly
    // (SketchFeature::MintEntityId), so a document written by an older build
    // simply keeps the small ids it has, and anything added later cannot
    // collide with them. `next_entity_id` in such a file is ignored -- but
    // has to be the count it was, not something a save would then drop.
    readctx::RequireCount(j, "next_entity_id", "sketch");
    //
    // Two entities sharing an id is refused rather than loaded: a face's
    // stable name is "<feature>/g<entityId>", so a duplicate makes that name
    // — and every fillet, mate or dimension keyed on it — ambiguous, while
    // the document rebuilds perfectly and says nothing.
    {
      std::set<uint32_t> seen;
      for (const auto& e : sk->entities) {
        const uint32_t id = sketch::EntityId(e);
        if (id != 0 && !seen.insert(id).second) {
          throw std::runtime_error(
              "sketch \"" + sk->GetName() + "\" has two entities with id " +
              std::to_string(id) +
              " — a merge kept both; the face names built from it would be "
              "ambiguous, so keep one and reopen");
        }
      }
    }
    // A split piece's origin: an entity of this sketch, not the piece
    // itself. One naming no entity was not written by the app, which writes
    // only an origin still in the sketch (SketchFeature::SplitOrigin).
    for (const auto& [slot, from] : pendingFrom) {
      const uint32_t id = sketch::EntityId(sk->entities[slot]);
      const bool known = std::any_of(
          sk->entities.begin(), sk->entities.end(),
          [&](const sketch::Entity& e) { return sketch::EntityId(e) == from; });
      if (!known || from == id)
        throw std::runtime_error(
            "sketch '" + name + "': entity " + std::to_string(id) +
            " was split from entity " + std::to_string(from) +
            (from == id ? ", itself" : ", which is not in the sketch"));
      sk->splitFrom[id] = from;
    }
    // Re-key the collected entity exprs by final stable id (positions are
    // still valid — the rect expansion below is what reorders).
    for (auto& [slot, exprs] : pendingEntityExprs) {
      const uint32_t id = sketch::EntityId(sk->entities[slot]);
      if (id != 0)
        sk->entityExprs[id] = std::move(exprs);
    }
    // Now expand the placeholder rects into real lines (AddEntity mints
    // non-colliding ids). Drop any constraint that
    // referenced a rigid rect — those were solver no-ops.
    if (!legacyRects.empty()) {
      std::vector<uint32_t> rectIds;
      for (size_t slot : rectSlots) // ids are final; migration didn't reorder
        rectIds.push_back(sketch::EntityId(sk->entities[slot]));
      auto isRect = [&](uint32_t id) {
        return std::find(rectIds.begin(), rectIds.end(), id) != rectIds.end();
      };
      sk->entities.erase(std::remove_if(sk->entities.begin(),
                                        sk->entities.end(),
                                        [&](const sketch::Entity& e) {
                                          return isRect(sketch::EntityId(e));
                                        }),
                         sk->entities.end());
      sk->constraints.erase(
          std::remove_if(sk->constraints.begin(), sk->constraints.end(),
                         [&](const sketch::Constraint& c) {
                           return isRect(c.a.entity) || isRect(c.b.entity);
                         }),
          sk->constraints.end());
      // The four lines a legacy rectangle expands into get DETERMINISTIC ids,
      // not the collision-resistant random ones AddEntity mints.
      //
      // A face's stable name is "<feature>/g<entityId>", so random ids here
      // meant the same pre-v5 file loaded twice produced DIFFERENT face names
      // for the same geometry — identical volume and bounding box, and every
      // fillet, mate connector, dimension or CAM target keyed on one of those
      // names pointing somewhere else. Caught by
      // `Determinism: two independent loads agree, body for body`.
      //
      // Random is right where it came from: two people ADDING entities to a
      // shared sketch offline must not mint the same id (C6, 2026-08-22). A
      // migration is not that — it is a pure function of the bytes on disk,
      // and two people opening the same old file must get the same answer.
      // Ids continue past the highest already present, so they cannot collide
      // with the ones the file carries.
      // Past every id the FILE ever used, including the rect placeholders
      // just erased — not merely past the surviving entities. Handing a new
      // line the id the rectangle itself had would make an older reference to
      // "<feature>/g<rectId>" resolve to a real edge instead of failing, which
      // is the silent repoint this whole scheme exists to prevent.
      uint32_t nextMigrated = 0;
      for (const auto& e : sk->entities)
        nextMigrated = std::max(nextMigrated, sketch::EntityId(e));
      for (const uint32_t id : rectIds)
        nextMigrated = std::max(nextMigrated, id);
      for (const auto& [c1, c2, construction] : legacyRects) {
        const std::array<uint32_t, 4> minted = sk->AddRectangle(c1, c2);
        for (const uint32_t from : minted) {
          const uint32_t to = ++nextMigrated;
          for (auto& e : sk->entities)
            if (sketch::EntityId(e) == from) {
              sketch::SetEntityId(e, to);
              sketch::SetConstruction(e, construction);
            }
          // AddRectangle writes eight constraints over exactly these ids.
          for (auto& c : sk->constraints) {
            if (c.a.entity == from)
              c.a.entity = to;
            if (c.b.entity == from)
              c.b.entity = to;
            if (c.c.entity == from)
              c.c.entity = to;
          }
        }
      }
    }
    for (const auto& oj : j.value("derived_ops", json::array()))
      sk->derived.push_back(DerivedOpFromJson(oj));
    // An op whose copies name a source or an axis the sketch does not have
    // lost it: the regeneration would delete every such copy with no word.
    for (const auto& op : sk->derived) {
      if (op.kind == sketch::DerivedKind::LinkedCopy && op.sourceSketchId != 0)
        continue;
      const auto has = [&](uint32_t id) {
        return sk->IndexOfEntity(id) != std::numeric_limits<size_t>::max();
      };
      for (const auto& inst : op.instances)
        if (!has(inst.sourceId) || !has(inst.genId))
          throw std::runtime_error(
              "sketch '" + name + "': a derived copy names entity " +
              std::to_string(has(inst.sourceId) ? inst.genId : inst.sourceId) +
              ", which the sketch does not have");
      if (op.kind == sketch::DerivedKind::Mirror && !op.instances.empty() &&
          !sketch::IsDatum(op.axisEntity) && !has(op.axisEntity))
        throw std::runtime_error("sketch '" + name +
                                 "': its mirror's axis, "
                                 "entity " +
                                 std::to_string(op.axisEntity) +
                                 ", is not in it");
    }
    if (!sk->derived.empty())
      sk->RegenerateDerived(); // re-verify generated geometry (id-stable)
    for (const auto& ej : j.value("external", json::array())) { // v48
      if (ej.is_object() && ej.value("kind", std::string()) == "section") {
        // v214: where the sketch's plane cuts the bodies
        // (docs/sketching/README.md#a-section-into-a-sketch).
        readctx::RefuseUnknownKeys(
            ej, {"kind", "fit", "bodies", "tolerance_mm", "gen_ids", "detail"},
            "sketch section");
        sketch::ExternalGeom eg;
        eg.kind = sketch::ExternalKind::Section;
        const std::string fit = ej.value("fit", std::string("arcs"));
        const auto parsed = sketch::SectionFitFromString(fit);
        if (!parsed)
          throw std::runtime_error(
              "a sketch section's fit '" + fit.substr(0, 40) +
              "' is not one (fits: " + sketch::kSectionFits + ")");
        eg.fit = *parsed;
        if (ej.contains("tolerance_mm")) {
          const json& t = ej.at("tolerance_mm");
          if (!t.is_number() || !std::isfinite(t.get<double>()) ||
              !(t.get<double>() > 0.0))
            throw std::runtime_error(
                "a sketch section's tolerance_mm is a number above 0, got " +
                t.dump().substr(0, 40));
          eg.toleranceMm = t.get<double>();
        }
        if (ej.contains("detail")) { // v234: the pieces fit's
          const json& d = ej.at("detail");
          if (eg.fit != sketch::SectionFit::Pieces)
            throw std::runtime_error(
                "a sketch section's detail is the pieces fit's; this one's "
                "fit is " +
                fit);
          if (!d.is_number() || !(d.get<double>() >= 0.0) ||
              !(d.get<double>() <= 1.0))
            throw std::runtime_error(
                "a sketch section's detail is a number from 0 to 1, got " +
                d.dump().substr(0, 40));
          eg.detail = d.get<double>();
        }
        eg.sectionBodies = ej.value("bodies", std::vector<uint64_t>{});
        eg.genIds = ej.value("gen_ids", std::vector<uint32_t>{});
        sk->external.push_back(std::move(eg));
        continue;
      }
      readctx::RefuseUnknownKeys(
          ej, {"feature_id", "element", "kind", "gen_ids", "fingerprint"},
          "sketch external reference");
      sketch::ExternalGeom eg;
      eg.ref = ElementRef{ej.value("feature_id", uint64_t{0}),
                          ej.value("element", std::string{})};
      eg.kind = ExternalKindFromString(ej.value("kind", std::string("face")));
      eg.genIds = ej.value("gen_ids", std::vector<uint32_t>{});
      if (ej.contains("fingerprint")) { // v195
        // Written whole or not at all: a part of one is damage, and read as
        // a default it would refuse the element it was taken from.
        const bool face = eg.kind == sketch::ExternalKind::Face;
        const char* sizeKey = face ? "area_mm2" : "length_mm";
        const json& p = ej.at("fingerprint");
        readctx::RefuseUnknownKeys(p,
                                   {"element", "shape", sizeKey, "centroid_mm"},
                                   "projection fingerprint");
        if (!p.contains("element") || !p.at("element").is_string() ||
            !p.contains("shape") || !p.at("shape").is_string() ||
            !p.contains(sizeKey) || !p.at(sizeKey).is_number() ||
            !HasArrayOf(p, "centroid_mm", 3))
          throw std::runtime_error(
              std::string("a projection fingerprint is {element, shape, ") +
              sizeKey + ", centroid_mm}, got " + p.dump().substr(0, 120));
        sketch::ElementPrint print;
        print.element = p.at("element").get<std::string>();
        // The writer writes only a print taken for its reference's own name:
        // another is damage to one of the two, and read as stale it would be
        // dropped by the next regeneration with nothing said.
        if (print.element != eg.ref.name)
          throw std::runtime_error("a projection fingerprint was taken for `" +
                                   print.element.substr(0, 80) +
                                   "`, but its reference names `" +
                                   eg.ref.name.substr(0, 80) +
                                   "`; a re-pointed reference is sent "
                                   "without its fingerprint, which the next "
                                   "regeneration takes afresh");
        print.shape = p.at("shape").get<std::string>();
        print.size = p.at(sizeKey).get<double>();
        const json& c = p.at("centroid_mm");
        print.centroid = {c[0].get<double>(), c[1].get<double>(),
                          c[2].get<double>()};
        eg.print = std::move(print);
      }
      sk->external.push_back(std::move(eg));
    }
    for (const auto& ij : j.value("images", json::array())) { // v49 underlays
      readctx::RefuseUnknownKeys(ij,
                                 {"id", "asset", "origin", "rotation",
                                  "units_per_pixel", "opacity", "width_px",
                                  "height_px", "hidden", "show_always"},
                                 "sketch image");
      sketch::ReferenceImage img;
      img.id = ij.value("id", uint32_t{0});
      img.asset = CheckedAssetName(ij.value("asset", std::string{}));
      img.origin = Vec2FromJson(ij.at("origin"));
      img.rotation = ij.value("rotation", 0.0);
      img.unitsPerPixel = ij.value("units_per_pixel", 1.0);
      img.opacity = ij.value("opacity", 0.5);
      img.widthPx = ij.value("width_px", 0);
      img.heightPx = ij.value("height_px", 0);
      img.hidden = ij.value("hidden", false);
      img.showAlways = ij.value("show_always", false); // v166
      // `bytes` are filled in out-of-band by the loader (assets/ file or the
      // single-file base64 blob), keyed by `asset`.
      sk->images.push_back(std::move(img));
    }
    if (!sk->images.empty()) {
      uint32_t maxImg = 0;
      for (const auto& img : sk->images)
        maxImg = std::max(maxImg, img.id);
      sk->nextImageId = std::max<uint32_t>(
          {maxImg + 1, j.value("next_image_id", uint32_t{0})});
    }
    if (j.contains("traced")) { // v234
      const json& tj = j.at("traced");
      if (!tj.is_array())
        throw std::runtime_error("sketch '" + name +
                                 "': traced is a list, got " +
                                 tj.dump().substr(0, 60));
      for (const json& t : tj) {
        if (!t.is_object())
          throw std::runtime_error("sketch '" + name +
                                   "': a traced record is an object, got " +
                                   t.dump().substr(0, 60));
        readctx::RefuseUnknownKeys(
            t, {"entity", "section", "chain", "from", "to"}, "traced record");
        for (const char* key : {"entity", "section", "chain", "from", "to"})
          if (!t.contains(key) || !t.at(key).is_number_integer() ||
              t.at(key).get<int64_t>() < 0 ||
              t.at(key).get<int64_t>() > 0xffffffffLL)
            throw std::runtime_error(
                "sketch '" + name + "': a traced record's " + key +
                " is a whole number 0 or more, got " +
                (t.contains(key) ? t.at(key).dump().substr(0, 40)
                                 : std::string("none")));
        sketch::TracedFrom r;
        r.entity = t.at("entity").get<uint32_t>();
        r.section = t.at("section").get<uint32_t>();
        r.chain = t.at("chain").get<uint32_t>();
        r.from = t.at("from").get<uint32_t>();
        r.to = t.at("to").get<uint32_t>();
        if (sk->IndexOfEntity(r.entity) == std::numeric_limits<size_t>::max())
          throw std::runtime_error(
              "sketch '" + name + "': a traced record names entity " +
              std::to_string(r.entity) + ", which the sketch does not have");
        if (r.section >= sk->external.size() ||
            sk->external[r.section].kind != sketch::ExternalKind::Section)
          throw std::runtime_error(
              "sketch '" + name + "': entity " + std::to_string(r.entity) +
              " is traced from external " + std::to_string(r.section) +
              ", which is not a section of the sketch");
        sk->traced.push_back(r);
      }
    }
    sk->planeRef =
        j.value("plane_ref", uint64_t{0}); // absent (pre-v12) = baked
    sk->planeRefSketch = j.value("plane_ref_sketch", uint64_t{0}); // v193
    if (j.contains("face_ref")) { // v16: attached body face
      const json& fr = j.at("face_ref");
      refKeys(fr, "face_ref");
      sk->faceRef = ElementRef{fr.value("feature_id", uint64_t{0}),
                               fr.value("element", std::string{})};
      // Written only when set: half of one would be dropped by the save,
      // and the sketch would come loose from its face.
      if (!sk->faceRef.IsSet())
        throw std::runtime_error("sketch '" + name + "': face_ref " +
                                 fr.dump() + " names no face");
    }
    out = std::move(sk);
  } else if (type == "Extrude") {
    // `distance` is optional when a `distance_expr` drives it (mirrors
    // Revolve's `angle`/`angle_expr`): the literal is just the last-good value
    // the expr overwrites on regen, so an extrude authored with only
    // `distance_expr` still builds a body instead of erroring on a missing key.
    auto ext = std::make_unique<ExtrudeFeature>(
        name, IdField(j, "sketch_id", true), j.value("distance", 1.0),
        ExtrudeModeFromString(j.value("mode", "new_body")),
        j.value("reversed", false));
    ext->distance.expr =
        j.value("distance_expr", std::string{}); // absent (pre-v11) = literal
    // End condition (v18); absent = blind.
    const std::string end = j.value("end_mode", "blind");
    // An end this build does not know is refused, never read as blind.
    bool knownEnd = false;
    for (const ExtrudeEnd e :
         {ExtrudeEnd::Blind, ExtrudeEnd::Symmetric, ExtrudeEnd::TwoSided,
          ExtrudeEnd::UpToFace, ExtrudeEnd::ThroughAll, // v52
          ExtrudeEnd::ThroughAllBoth})                  // v302
      if (end == ExtrudeEndName(e)) {
        ext->endMode = e;
        knownEnd = true;
      }
    if (!knownEnd)
      throw std::runtime_error("unknown extrude end_mode '" + end +
                               "' (expected one of: blind, symmetric, "
                               "two_sided, up_to_face, through_all, "
                               "through_all_both)");
    ext->distance2 = j.value("distance2", 1.0);
    ext->distance2.expr = ReadExprText(j, "distance2");
    ext->twistDeg = j.value("twist_deg", 0.0); // v168
    ext->twistDeg.expr = ReadExprText(j, "twist");
    ext->herringbone = j.value("herringbone", false);
    ext->taperDeg = j.value("taper_deg", 0.0); // v183
    ext->taperDeg.expr = ReadExprText(j, "taper");
    if (j.contains("regions")) // v34
      ext->regions = j["regions"].get<std::vector<std::vector<uint32_t>>>();
    if (j.contains("bodies")) { // v304
      ext->cutBodies = UniqueIds(j.at("bodies"), "bodies");
      // Absent is every body; an empty list names none, and read as every
      // body it would cut what it says it leaves whole.
      if (ext->cutBodies.empty())
        throw std::runtime_error(
            "extrude bodies: an empty list names no body to cut (list the "
            "ids of the features that created the bodies to cut, or leave "
            "`bodies` out to cut every body)");
    }
    if (j.contains("end_target")) {
      refKeys(j["end_target"], "end_target");
      ext->endTarget =
          ElementRef{j["end_target"].value("feature_id", uint64_t{0}),
                     j["end_target"].value("element", std::string{})};
    }
    if (j.contains("thin")) { // v18
      const json& t = j["thin"];
      readctx::RefuseUnknownKeys(t, {"thickness", "thickness_expr", "side"},
                                 "thin");
      ext->thin = true;
      ext->thinThickness = t.value("thickness", 1.0);
      ext->thinThickness.expr = ReadExprText(t, "thickness");
      const std::string side = t.value("side", "out");
      if (side == "out")
        ext->thinSide = sketch::ThinSide::Out;
      else if (side == "in")
        ext->thinSide = sketch::ThinSide::In;
      else if (side == "both")
        ext->thinSide = sketch::ThinSide::Both;
      else
        throw std::runtime_error("unknown thin side: " + side +
                                 "; sides: out, in, both");
    }
    out = std::move(ext);
  } else if (type == "Box") {
    auto box = std::make_unique<BoxFeature>(
        name, Vec3FromJson(j.at("position")), j.at("width").get<double>(),
        j.at("height").get<double>(), j.at("depth").get<double>());
    // v61 expression fields; absent in an older file, which just means the
    // dimension is a literal.
    box->width.expr = ReadExprText(j, "width");
    box->height.expr = ReadExprText(j, "height");
    box->depth.expr = ReadExprText(j, "depth");
    box->positionExpr = ReadVec3Exprs(j, "position"); // v222
    out = std::move(box);
  } else if (type == "Sphere") {
    auto sph = std::make_unique<SphereFeature>(
        name, Vec3FromJson(j.at("center")), j.at("radius").get<double>());
    sph->radius.expr = ReadExprText(j, "radius");
    sph->centerExpr = ReadVec3Exprs(j, "center"); // v222
    out = std::move(sph);
  } else if (type == "Cylinder") {
    auto cyl = std::make_unique<CylinderFeature>(
        name, Vec3FromJson(j.at("center")), Vec3FromJson(j.at("direction")),
        j.at("radius").get<double>(), j.at("height").get<double>());
    cyl->radius.expr = ReadExprText(j, "radius");
    cyl->height.expr = ReadExprText(j, "height");
    cyl->centerExpr = ReadVec3Exprs(j, "center"); // v222
    out = std::move(cyl);
  } else if (type == "Fastener") {
    // `length` is OPTIONAL, because whether it means anything is the
    // standard's business and not the loader's: a nut and a washer have none,
    // and requiring one here made them unreachable through add_feature while
    // the feature itself was perfectly able to build them. A screw without one
    // is still refused — by Execute, which knows which is which.
    // Stated, it is above 0: the writer omits a nut's none, so a 0 or a
    // -1 would not be written back.
    if (j.contains("length") && !(j.at("length").get<double>() > 0.0))
      throw std::runtime_error("Fastener '" + name + "': length " +
                               j.at("length").dump() +
                               " is not a length (a nut or a washer states "
                               "none)");
    auto fastener = std::make_unique<FastenerFeature>(
        name, j.at("standard").get<std::string>(),
        j.at("size").get<std::string>(), j.value("length", 0.0));
    fastener->length.expr = ReadExprText(j, "length");
    fastener->drive = j.value("drive", std::string{});
    if (j.contains("property_class")) { // v281
      const json& c = j.at("property_class");
      if (!c.is_string() || c.get<std::string>().empty())
        throw std::runtime_error("Fastener '" + name +
                                 "': property_class is a class's name (" +
                                 parts::KnownClasses() + "), not " + c.dump());
      fastener->propertyClass = c.get<std::string>();
    }
    out = std::move(fastener);
  } else if (type == "Bearing") {
    out = std::make_unique<BearingFeature>(
        name, j.at("designation").get<std::string>());
  } else if (type == "SphericalBearing") { // v245
    // An unknown designation is refused by Execute, naming what is carried.
    out = std::make_unique<SphericalBearingFeature>(
        name, j.at("designation").get<std::string>());
  } else if (type == "RodEnd") { // v245
    out = std::make_unique<RodEndFeature>(
        name, j.at("designation").get<std::string>());
  } else if (type == "SphericalInnerRing") { // v245
    out = std::make_unique<SphericalInnerRingFeature>(
        name, j.at("designation").get<std::string>());
  } else if (type == "HoseClamp") { // v288
    auto clamp = std::make_unique<HoseClampFeature>(
        name, j.at("size").get<std::string>(), j.value("clamp_d_mm", 0.0));
    if (!ReadExpr(j, "clamp_d_mm", clamp->clampDMm))
      throw std::runtime_error("HoseClamp '" + name +
                               "' needs clamp_d_mm (or clamp_d_mm_expr)");
    out = std::move(clamp);
  } else if (type == "RetainingRing") { // v156
    // An unknown standard or size is refused by Execute, naming what is
    // carried — the same door add_feature and a file come in by.
    auto ring = std::make_unique<RetainingRingFeature>(
        name, j.at("standard").get<std::string>(), j.value("size", 0.0));
    if (!ReadExpr(j, "size", ring->size))
      throw std::runtime_error("RetainingRing '" + name +
                               "' needs a size (or size_expr)");
    out = std::move(ring);
  } else if (type == "RetainingRingGroove") { // v156
    const auto ref = [&](const char* key) {
      const json& rj = j.at(key);
      refKeys(rj, key);
      return ElementRef{rj.at("feature_id").get<uint64_t>(),
                        rj.at("element").get<std::string>()};
    };
    auto groove = std::make_unique<RetainingRingGrooveFeature>(
        name, ref("face"), ref("from"), j.at("offset").get<double>());
    groove->offset.expr = ReadExprText(j, "offset");
    groove->standard = j.value("standard", std::string{});
    out = std::move(groove);
  } else if (type == "SnapHook") { // v238
    const json& rj = j.at("face");
    refKeys(rj, "face");
    auto hook = std::make_unique<SnapHookFeature>(
        name, ElementRef{rj.at("feature_id").get<uint64_t>(),
                         rj.at("element").get<std::string>()});
    const auto vec3 = [&](const char* key, const char* what) {
      const json& v = j.at(key);
      if (!v.is_array() || v.size() != 3 || !v[0].is_number() ||
          !v[1].is_number() || !v[2].is_number())
        throw std::runtime_error(std::string(key) + " is " + what +
                                 ", [x, y, z]");
      return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    if (j.contains("at_mm"))
      hook->at = vec3("at_mm", "a point on the face in mm");
    if (j.contains("toward"))
      hook->toward = vec3("toward", "the way the nose points");
    for (const auto& [key, v] : SnapHookSizes(*hook)) {
      if (j.contains(key) && !j.at(key).is_number())
        throw std::runtime_error(std::string("SnapHook ") + key +
                                 " must be a number");
      (void)ReadExpr(j, key, *v);
    }
    out = std::move(hook);
  } else if (type == "Import") {
    auto imp =
        std::make_unique<ImportFeature>(name, j.at("path").get<std::string>());
    imp->keepOrigin = j.value("keep_origin", false); // v97
    if (j.contains("units")) { // v103; refused, never read as mm
      const std::string u = j.at("units").get<std::string>();
      if (!units::LengthFromString(u, imp->lengthUnit)) {
        std::string accepted;
        for (const char* n : units::LengthNames())
          accepted += (accepted.empty() ? "" : ", ") + std::string(n);
        throw std::runtime_error("Import: unknown units '" + u +
                                 "'. Accepted: " + accepted);
      }
    }
    if (j.contains("color")) {
      imp->hasColor = true;
      imp->color = Vec3FromJson(j.at("color"));
    }
    if (j.contains("up_axis")) { // v190; refused, never read as auto
      const json& u = j.at("up_axis");
      if (!u.is_string() ||
          !interchange::UpAxisFromString(u.get<std::string>(), imp->upAxis))
        throw std::runtime_error(
            "Import: unknown up_axis " + u.dump() +
            ". Accepted: " + interchange::AcceptedUpAxes());
    }
    if (j.contains("turn_deg")) { // v190
      if (!j.at("turn_deg").is_number() ||
          !std::isfinite(j.at("turn_deg").get<double>()))
        throw std::runtime_error("Import: turn_deg is a number of degrees");
      imp->turnDeg = j.at("turn_deg").get<double>();
    }
    if (j.contains("representation")) { // v200; refused, never read as facets
      const json& r = j.at("representation");
      const auto rep =
          r.is_string() ? mesh::RepresentationFromString(r.get<std::string>())
                        : std::nullopt;
      if (!rep)
        throw std::runtime_error(
            "Import: unknown representation " + r.dump() +
            ". Accepted: " + mesh::AcceptedRepresentations());
      imp->representation = *rep;
    }
    if (j.contains("min_sides")) { // v200
      const json& m = j.at("min_sides");
      if (!m.is_number_integer() || m.get<int64_t>() < mesh::kMinSidesLowest ||
          m.get<int64_t>() > mesh::kMinSidesHighest)
        throw std::runtime_error(
            "Import: min_sides is a whole number of sides, " +
            std::to_string(mesh::kMinSidesLowest) + " to " +
            std::to_string(mesh::kMinSidesHighest) + "; got " + m.dump());
      if (imp->representation != mesh::Representation::Recognize &&
          imp->representation != mesh::Representation::Auto) // v205
        throw std::runtime_error(
            "Import: min_sides is for representation: recognize or auto");
      imp->minSides = m.get<int>();
    }
    if (j.contains("placement")) { // v213
      importplace::ReadPlacement(j.at("placement"), imp->placement, "Import");
      imp->translateExpr = ReadVec3Exprs(j.at("placement"), "translate_mm");
      imp->rotateExpr = ReadVec3Exprs(j.at("placement"), "rotate_deg");
    }
    if (j.contains("scale")) // v213
      importplace::ReadScale(j.at("scale"), imp->placement, "Import");
    imp->scaleExpr = ReadExprText(j, "scale");   // v224
    imp->turnExpr = ReadExprText(j, "turn_deg"); // v224
    if (j.contains("stored")) {                  // v267
      const json& st = j.at("stored");
      if (!st.is_string() || st.get<std::string>().rfind("import-", 0) != 0)
        throw std::runtime_error(
            "Import: stored names the document's copy of the file, an asset "
            "'import-<hash>.<ext>'; got " +
            st.dump());
      imp->stored = st.get<std::string>();
    }
    if (j.contains("split_shells")) { // v267
      const json& sp = j.at("split_shells");
      if (!sp.is_boolean())
        throw std::runtime_error("Import: split_shells is true or false, not " +
                                 sp.dump());
      imp->splitShells = sp.get<bool>();
    }
    out = std::move(imp);
  } else if (type == "Template") {
    // A request names the template and gives values; the add_feature
    // handler takes the definition from the project's library and parses
    // the values against it. A saved instance carries both.
    auto tf = std::make_unique<TemplateFeature>(name);
    tf->templateName = j.value("template", std::string{});
    // Written beside the definition, which carries its own; not read.
    readctx::RequireCount(j, "revision", "Template");
    if (j.contains("definition")) {
      tf->definition = tmpl::FromJson(j.at("definition"));
      // A value names a parameter of the definition (a number's `_expr`
      // beside it); any other key would be read by nothing and dropped by
      // the next save.
      if (j.contains("parameters") && j.at("parameters").is_object())
        for (const auto& [key, v] : j.at("parameters").items()) {
          const tmpl::Param* p = tf->definition.FindParam(key);
          if (p == nullptr && key.ends_with("_expr"))
            p = tf->definition.FindParam(key.substr(0, key.size() - 5));
          if (p == nullptr) {
            std::string names;
            for (const tmpl::Param& q : tf->definition.params)
              names += (names.empty() ? "" : ", ") + q.name;
            throw std::runtime_error(
                "Template '" + name + "': parameters names '" + key +
                "', which template '" + tf->templateName +
                "' does not have (it has: " +
                (names.empty() ? std::string("none") : names) + ")");
          }
        }
      const json on = j.value("on", json());
      tf->values = tmpl::ValuesFromJson(
          tf->definition, j.value("parameters", json::object()), &on);
      for (const json& pair : j.value("ids", json::array()))
        tf->ids.emplace_back(pair.at(0).get<uint64_t>(),
                             pair.at(1).get<uint64_t>());
    }
    out = std::move(tf);
  } else if (type == "Derived") {
    auto d = std::make_unique<DerivedFeature>(
        name, j.at("source_part").get<uint64_t>());
    d->sourceName = j.value("source_name", std::string{});
    d->sourceConfiguration = j.value("configuration", uint64_t{0}); // v133
    if (j.contains("bodies"))
      d->bodies = UniqueIds(j.at("bodies"), "bodies");
    if (j.contains("body_names")) // v85
      d->bodyNames = j.at("body_names").get<std::vector<std::string>>();
    if (j.contains("sketches")) // v193
      d->sketches = UniqueIds(j.at("sketches"), "sketches");
    if (j.contains("sketch_names")) // v193
      d->sketchNames = j.at("sketch_names").get<std::vector<std::string>>();
    d->follow = j.value("follow", true); // v193
    if (j.contains("placement")) {
      const json& pl = j.at("placement");
      readctx::RefuseUnknownKeys(
          pl, {"position", "position_expr", "orientation"}, "placement");
      if (pl.contains("position"))
        d->position = Vec3FromJson(pl.at("position"));
      d->positionExpr = ReadVec3Exprs(pl, "position");
      if (pl.contains("orientation"))
        d->orientation = QuatFromJson(pl.at("orientation"));
    }
    d->reference = j.value("reference", true);
    if (j.contains("snapshot")) {
      const json& snap = j.at("snapshot");
      // `source_chain_hash` (before v193) is read and dropped: the key is
      // then computed from the snapshot itself (derived::StoredKey).
      readctx::RefuseUnknownKeys(
          snap, {"source_chain_hash", "source_key", "bodies", "sketches"},
          "snapshot");
      if (snap.contains("source_key") &&
          !inputhash::FromHex(snap.at("source_key").get<std::string>(),
                              d->sourceKey))
        throw std::runtime_error("Derived '" + name + "': source_key '" +
                                 snap.at("source_key").get<std::string>() +
                                 "' is not 0x and 16 hex digits");
      for (const json& sj : snap.value("sketches", json::array())) {
        readctx::RefuseUnknownKeys(
            sj, {"source_id", "name", "plane", "entities"}, "snapshot sketch");
        DerivedSketch ds;
        ds.sourceSketch = sj.at("source_id").get<uint64_t>();
        ds.name = sj.value("name", std::string{});
        const json& pl = sj.at("plane");
        readctx::RefuseUnknownKeys(pl, {"origin", "normal", "uAxis"},
                                   "snapshot sketch plane");
        RequirePlaneFrame(Vec3FromJson(pl.at("normal")),
                          Vec3FromJson(pl.at("uAxis")),
                          "snapshot sketch plane");
        ds.plane = SketchPlane(Vec3FromJson(pl.at("origin")),
                               Vec3FromJson(pl.at("normal")),
                               Vec3FromJson(pl.at("uAxis")));
        std::set<uint32_t> ids;
        for (const json& ej : sj.value("entities", json::array())) {
          sketch::Entity e = EntityFromJson(ej);
          // Projections name an entity by its id, and the writer writes
          // every one: an entity without one is damage, never a sketch sent
          // without ids to be stamped (that is a live sketch's form).
          if (sketch::EntityId(e) == 0)
            throw std::runtime_error("Derived '" + name + "': copied sketch '" +
                                     ds.name +
                                     "' holds an entity without an id");
          // Two of one id would be one name for two curves.
          if (!ids.insert(sketch::EntityId(e)).second)
            throw std::runtime_error("Derived '" + name + "': copied sketch '" +
                                     ds.name + "' holds entity id " +
                                     std::to_string(sketch::EntityId(e)) +
                                     " twice");
          ds.entities.push_back(std::move(e));
        }
        if (std::any_of(d->sketchSnapshot.begin(), d->sketchSnapshot.end(),
                        [&](const DerivedSketch& o) {
                          return o.sourceSketch == ds.sourceSketch;
                        }))
          throw std::runtime_error("Derived '" + name +
                                   "': its snapshot holds sketch " +
                                   std::to_string(ds.sourceSketch) + " twice");
        d->sketchSnapshot.push_back(std::move(ds));
      }
      // A body written twice, whole, is a copy no source has (a damaged
      // file grown to twenty thousand of one took seconds to read).
      std::set<std::string> seenBodies;
      for (const json& bj : snap.value("bodies", json::array())) {
        if (!seenBodies.insert(bj.dump()).second)
          throw std::runtime_error("Derived '" + name +
                                   "': its snapshot holds one body twice");
        readctx::RefuseUnknownKeys(
            bj,
            {"asset", "name", "material", "source_created_by", "element_map",
             "display_color", "fit_bands", "mass_override"},
            "snapshot body");
        DerivedBody b;
        b.asset = CheckedAssetName(bj.at("asset").get<std::string>());
        b.name = bj.value("name", std::string{});
        b.material = bj.value("material", std::string{});
        b.sourceCreatedBy = bj.value("source_created_by", uint64_t{0});
        b.elementMap =
            ElementMapFromJson(bj.value("element_map", json::object()));
        if (bj.contains("display_color")) {
          b.hasDisplayColor = true;
          b.displayColor = Vec3FromJson(bj.at("display_color"));
        }
        if (bj.contains("mass_override")) // v240
          b.massOverride = MassOverrideFromJson(bj.at("mass_override"),
                                                "snapshot body mass_override");
        for (const json& fj : bj.value("fit_bands", json::array())) { // v182
          readctx::RefuseUnknownKeys(fj,
                                     {"face", "lower", "upper", "side",
                                      "allowance", "printed_press", "label"},
                                     "fit band");
          FitBand f;
          f.face.name = fj.at("face").get<std::string>();
          f.lower = fj.at("lower").get<double>();
          f.upper = fj.at("upper").get<double>();
          const std::string side = fj.at("side").get<std::string>();
          if (side == "hole")
            f.side = FitBand::Side::Hole;
          else if (side == "shaft")
            f.side = FitBand::Side::Shaft;
          else if (side != "either")
            throw std::runtime_error("Derived '" + name +
                                     "': a fit band's side is '" + side +
                                     "' (accepted: hole, shaft, either)");
          f.allowance = fj.value("allowance", 0.0);
          f.printedPress = fj.value("printed_press", false);
          f.label = fj.value("label", std::string{});
          b.fitBands.push_back(std::move(f));
        }
        d->snapshot.push_back(std::move(b));
      }
    }
    out = std::move(d);
  } else if (type == "DatumPlane") {
    auto dp = std::make_unique<DatumPlaneFeature>(
        name, DatumPlaneKindFromString(j.at("kind").get<std::string>()));
    dp->parentId = IdField(j, "parent_id", false);
    if (j.contains("base_plane"))
      dp->basePlane =
          PlaneTypeFromString(j.at("base_plane").get<std::string>());
    switch (dp->kind) {
    case DatumPlaneKind::Offset:
      dp->offset = j.value("offset", 0.0);
      dp->offset.expr = ReadExprText(j, "offset");
      dp->flip = j.value("flip", false);
      break;
    case DatumPlaneKind::Angled:
      dp->axis = AxisRefFromJson(j.at("axis"));
      dp->angleDeg = j.value("angle_deg", 0.0);
      dp->angleDeg.expr = ReadExprText(j, "angle");
      break;
    case DatumPlaneKind::ThroughPoints: {
      const json& pts = j.at("points");
      RequireArrayOf(pts, 3, "three points, each [x, y, z] or {frame: id}");
      glm::dvec3* p[3] = {&dp->p0, &dp->p1, &dp->p2};
      for (size_t i = 0; i < 3; i++)
        ReadDatumPoint(pts.at(i), "DatumPlane point " + std::to_string(i),
                       dp->pFrame[i], *p[i]);
      const auto t = ReadPointExprs(j, "points", 3); // v222
      RefuseFramePointExprs({dp->pFrame[0], dp->pFrame[1], dp->pFrame[2]}, t,
                            "DatumPlane point");
      dp->pExpr = {t[0], t[1], t[2]};
      break;
    }
    case DatumPlaneKind::FromFit:
      dp->fit =
          FitRefFromJson(j.at("fit"), "DatumPlane fit", {mesh::Kind::Plane});
      break;
    }
    out = std::move(dp);
  } else if (type == "Revolve") {
    auto rev = std::make_unique<RevolveFeature>(
        name, IdField(j, "sketch_id", true), j.value("angle_deg", 360.0),
        ExtrudeModeFromString(j.value("mode", "new_body")),
        j.value("reversed", false));
    rev->axis = AxisRefFromJson(j.at("axis"));
    rev->angleDeg.expr = ReadExprText(j, "angle");
    rev->symmetric = j.value("symmetric", false);
    if (j.contains("regions")) // v34
      rev->regions = j["regions"].get<std::vector<std::vector<uint32_t>>>();
    out = std::move(rev);
  } else if (type == "DatumAxis") {
    auto da = std::make_unique<DatumAxisFeature>(
        name, DatumAxisKindFromString(j.at("kind").get<std::string>()));
    switch (da->kind) {
    case DatumAxisKind::TwoPoints: {
      const json& pts = j.at("points");
      RequireArrayOf(pts, 2, "two points, each [x, y, z] or {frame: id}");
      ReadDatumPoint(pts.at(0), "DatumAxis point 0", da->pFrame[0], da->p0);
      ReadDatumPoint(pts.at(1), "DatumAxis point 1", da->pFrame[1], da->p1);
      const auto t = ReadPointExprs(j, "points", 2); // v222
      RefuseFramePointExprs({da->pFrame[0], da->pFrame[1]}, t,
                            "DatumAxis point");
      da->pExpr = {t[0], t[1]};
      break;
    }
    case DatumAxisKind::SketchLine:
      da->sketchId = IdField(j, "sketch_id", true);
      da->entityId = EntityIdFromJson(j.at("entity_id"), "DatumAxis entity_id");
      break;
    case DatumAxisKind::GlobalX:
    case DatumAxisKind::GlobalY:
    case DatumAxisKind::GlobalZ:
      break;
    case DatumAxisKind::FromFit:
      // v231: a torus too.
      da->fit = FitRefFromJson(
          j.at("fit"), "DatumAxis fit",
          {mesh::Kind::Cylinder, mesh::Kind::Cone, mesh::Kind::Torus});
      break;
    }
    out = std::move(da);
  } else if (type == "Frame") { // v86
    auto fr = std::make_unique<FrameFeature>(
        name, FrameKindFromString(j.at("kind").get<std::string>()));
    const auto triple = [&](const char* key, double* out, bool required) {
      if (!j.contains(key)) {
        if (required)
          throw std::runtime_error(std::string("Frame '") + name + "' needs " +
                                   key + " [x, y, z]");
        return;
      }
      const json& a = j.at(key);
      if (!a.is_array() || a.size() != 3)
        throw std::runtime_error(std::string("Frame '") + name + "': " + key +
                                 " is [x, y, z]");
      for (size_t i = 0; i < 3; i++)
        out[i] = a.at(i).get<double>();
    };
    const auto exprTriple = [&](const char* key, std::string* out) {
      if (!j.contains(key))
        return;
      const json& a = j.at(key);
      if (!a.is_array() || a.size() != 3)
        throw std::runtime_error(std::string("Frame '") + name + "': " + key +
                                 " is [expr_x, expr_y, expr_z] (\"\" = "
                                 "literal)");
      for (size_t i = 0; i < 3; i++)
        out[i] = ExprTextFromJson(a.at(i), key);
    };
    switch (fr->kind) {
    case FrameKind::Explicit:
      triple("origin", fr->origin, /*required=*/false);
      exprTriple("origin_expr", fr->originExpr);
      if (j.contains("z_axis"))
        fr->zAxis = Vec3FromJson(j.at("z_axis"));
      if (j.contains("x_axis"))
        fr->xAxis = Vec3FromJson(j.at("x_axis"));
      break;
    case FrameKind::FromElement:
      if (!j.contains("elements") || !j.at("elements").is_array())
        throw std::runtime_error(
            std::string("Frame '") + name +
            "' from_element needs elements: [{feature_id, element}, ...]");
      for (const json& e : j.at("elements")) {
        refKeys(e, "frame element");
        fr->elements.push_back(ElementRefFromJson(e));
      }
      fr->flip = j.value("flip", false);
      break;
    case FrameKind::Offset:
      fr->parentId = IdField(j, "parent_id", false);
      triple("offset", fr->offset, /*required=*/false);
      exprTriple("offset_expr", fr->offsetExpr);
      triple("rotation_deg", fr->rotationDeg, /*required=*/false);
      exprTriple("rotation_expr", fr->rotationExpr);
      break;
    case FrameKind::Through: { // v272
      for (const char* key :
           {"z_axis", "x_axis", "elements", "flip", "parent_id", "offset",
            "offset_expr", "rotation_deg", "rotation_expr"})
        if (j.contains(key))
          throw std::runtime_error(std::string("Frame '") + name +
                                   "' of kind through takes no `" + key +
                                   "`: origin, toward and beside? are its "
                                   "points");
      const auto point = [&](const char* key, DatumPoint& p) {
        ReadDatumPoint(j.at(key), std::string("Frame '") + name + "' " + key,
                       p.frameId, p.at);
        p.expr = ReadVec3Exprs(j, key);
        if (p.frameId != 0 && AnyBound(p.expr))
          throw std::runtime_error(std::string("Frame '") + name + "' " + key +
                                   " stands on a frame and takes no " + key +
                                   "_expr");
      };
      for (const char* key : {"origin", "toward"})
        if (!j.contains(key))
          throw std::runtime_error(std::string("Frame '") + name +
                                   "' of kind through needs " + key +
                                   ": [x, y, z] or {frame: id}");
      point("origin", fr->throughOrigin);
      point("toward", fr->toward);
      if (j.contains("beside"))
        point("beside", fr->beside.emplace());
      else if (j.contains("beside_expr"))
        throw std::runtime_error(std::string("Frame '") + name +
                                 "': beside_expr without beside");
      break;
    }
    }
    if (j.contains("route")) { // v260
      const json& rb = j.at("route");
      if (!rb.is_object())
        throw std::runtime_error(std::string("Frame '") + name +
                                 "': route is {bore_mm, stub_mm?, "
                                 "internal_mm?, panel_hole_mm?}");
      readctx::RefuseUnknownKeys(
          rb,
          {"bore_mm", "bore_mm_expr", "stub_mm", "stub_mm_expr", "internal_mm",
           "internal_mm_expr", "panel_hole_mm", "panel_hole_mm_expr"},
          "Frame route");
      FrameRoute r;
      (void)rb.at("bore_mm"); // required: the hole the run goes through
      ReadExpr(rb, "bore_mm", r.boreMm);
      if (rb.contains("stub_mm"))
        ReadExpr(rb, "stub_mm", r.stubMm.emplace());
      if (rb.contains("internal_mm"))
        ReadExpr(rb, "internal_mm", r.internalMm.emplace());
      if (rb.contains("panel_hole_mm"))
        ReadExpr(rb, "panel_hole_mm", r.panelHoleMm.emplace());
      if (r.panelHoleMm &&
          !(std::isfinite(*r.panelHoleMm) && *r.panelHoleMm > r.boreMm.value))
        throw std::runtime_error(
            std::string("Frame '") + name +
            "': route's panel_hole_mm is the hole in the panel the part is "
            "fitted in, wider than its bore_mm");
      if (!(std::isfinite(r.boreMm.value) && r.boreMm.value > 0.0) ||
          (r.stubMm && !(std::isfinite(*r.stubMm) && *r.stubMm >= 0.0)) ||
          (r.internalMm &&
           !(std::isfinite(*r.internalMm) && *r.internalMm >= 0.0)))
        throw std::runtime_error(
            std::string("Frame '") + name +
            "': route's bore_mm is above 0, and stub_mm and internal_mm "
            "are not below 0");
      fr->route = r;
    }
    out = std::move(fr);
  } else if (type == "Curve3D") { // v42
    auto cv = std::make_unique<CurveFeature>(
        name, Curve3DKindFromString(j.at("kind").get<std::string>()));
    // The key table is every kind's; a key of another kind is refused, or
    // it would be read by nothing and dropped by the next save (a spline's
    // `closed` turned into `axis` loaded open).
    {
      std::vector<const char*> foreign;
      if (cv->kind == Curve3DKind::Helix)
        foreign = {"points", "points_expr", "degree", "degree_expr", "closed"};
      else
        foreign = {"origin",     "origin_expr",   "axis",       "pitch",
                   "pitch_expr", "turns",         "turns_expr", "left_handed",
                   "start_deg",  "start_deg_expr"};
      if (cv->kind != Curve3DKind::ControlPoly) {
        foreign.push_back("degree");
        foreign.push_back("degree_expr");
      }
      if (cv->kind == Curve3DKind::FitSpline ||
          cv->kind == Curve3DKind::ControlPoly ||
          cv->kind == Curve3DKind::Hermite) {
        foreign.push_back("radius");
        foreign.push_back("radius_expr");
      }
      if (cv->kind == Curve3DKind::Hermite) {
        foreign.push_back("closed");
      } else {
        foreign.push_back("tangents");
      }
      for (const char* key : foreign)
        if (j.contains(key))
          throw std::runtime_error("Curve3D '" + name + "' of kind " +
                                   j.at("kind").dump() + " takes no `" + key +
                                   "`");
    }
    // Each point [x, y, z] or {frame: id} (v272).
    const auto readPoints = [&] {
      std::vector<uint64_t> frames;
      for (const auto& pj : j.value("points", json::array())) {
        glm::dvec3 at(0.0);
        uint64_t frameId = 0;
        ReadDatumPoint(pj,
                       "Curve3D '" + name + "' point " +
                           std::to_string(cv->points.size()),
                       frameId, at);
        cv->points.push_back(at);
        frames.push_back(frameId);
      }
      cv->pointsExpr = ReadPointExprs(j, "points", cv->points.size());
      RefuseFramePointExprs(frames, cv->pointsExpr,
                            "Curve3D '" + name + "' point");
      if (std::any_of(frames.begin(), frames.end(),
                      [](uint64_t id) { return id != 0; }))
        cv->pointFrames = std::move(frames);
    };
    switch (cv->kind) {
    case Curve3DKind::FitSpline:
    case Curve3DKind::ControlPoly:
    case Curve3DKind::BentPath:
      readPoints();
      cv->degree = 3;
      ReadExpr(j, "degree", cv->degree);
      cv->closed = j.value("closed", false);
      if (cv->kind == Curve3DKind::BentPath) {
        cv->radius = j.value("radius", 0.0);
        cv->radius.expr = ReadExprText(j, "radius");
      }
      break;
    case Curve3DKind::Hermite: {
      readPoints();
      for (const auto& tj : j.value("tangents", json::array()))
        cv->tangents.push_back(Vec3FromJson(tj));
      if (cv->points.size() < 2 ||
          cv->tangents.size() != 2 * (cv->points.size() - 1))
        throw std::runtime_error(
            "Curve3D '" + name +
            "' of kind hermite: at least 2 `points` and two `tangents` per "
            "piece (its start's and its end's), " +
            std::to_string(
                cv->points.size() < 2 ? 2 : 2 * (cv->points.size() - 1)) +
            " here; got " + std::to_string(cv->tangents.size()));
      break;
    }
    case Curve3DKind::Helix:
      cv->axisOrigin = Vec3FromJson(j.at("origin"));
      cv->axisOriginExpr = ReadVec3Exprs(j, "origin");
      cv->axisDir = Vec3FromJson(j.at("axis"));
      cv->radius = j.value("radius", 1.0);
      cv->radius.expr = ReadExprText(j, "radius");
      cv->pitch = j.value("pitch", 1.0);
      cv->pitch.expr = ReadExprText(j, "pitch");
      cv->turns = j.value("turns", 1.0);
      cv->turns.expr = ReadExprText(j, "turns");
      cv->rightHanded = !j.value("left_handed", false);
      cv->startDeg = j.value("start_deg", 0.0);
      cv->startDeg.expr = ReadExprText(j, "start_deg");
      break;
    }
    out = std::move(cv);
  } else if (type == "Boolean") {
    out = std::make_unique<BooleanFeature>(
        name, IdField(j, "target_id", true), IdField(j, "tool_id", true),
        BooleanOpFromString(j.value("op", "union")));
  } else if (type == "Cradle") { // v211
    auto cr = std::make_unique<CradleFeature>(
        name, IdField(j, "target_id", true), IdField(j, "tool_id", true));
    if (j.contains("clearance_mm") || j.contains("clearance_mm_expr")) {
      cr->hasClearance = true;
      cr->clearanceMm = j.value("clearance_mm", 0.0);
      cr->clearanceMm.expr = ReadExprText(j, "clearance_mm");
    }
    if (j.contains("direction")) {
      const json& d = j.at("direction");
      if (!d.is_array() || d.size() != 3 || !d[0].is_number() ||
          !d[1].is_number() || !d[2].is_number())
        throw std::runtime_error(
            "Cradle direction is [x, y, z]: the way the object moves into "
            "the cradle, e.g. [0, 0, -1] (down)");
      cr->direction = {d[0].get<double>(), d[1].get<double>(),
                       d[2].get<double>()};
    }
    cr->directionExpr = ReadVec3Exprs(j, "direction");
    if (j.contains("sweep")) {
      if (!j.at("sweep").is_boolean())
        throw std::runtime_error("Cradle sweep is true or false, not " +
                                 j.at("sweep").dump());
      cr->sweep = j.at("sweep").get<bool>();
    }
    if (j.contains("resolution_mm") || j.contains("resolution_mm_expr")) {
      cr->hasResolution = true;
      cr->resolutionMm = j.value("resolution_mm", 0.0);
      cr->resolutionMm.expr = ReadExprText(j, "resolution_mm");
    }
    out = std::move(cr);
  } else if (type == "SweptVolume") { // v287
    auto sv = std::make_unique<SweptVolumeFeature>(name);
    sv->assembly = IdField(j, "assembly", true);
    if (!j.contains("studies") || !j.at("studies").is_array())
      throw std::runtime_error("SweptVolume requires `studies`: a list of the "
                               "assembly's motion study ids");
    sv->studies = UniqueIds(j.at("studies"), "studies");
    if (!j.contains("of") || !j.at("of").is_array() || j.at("of").empty())
      throw std::runtime_error(
          "SweptVolume requires `of`: a non-empty list of occurrence ids or "
          "id chains such as \"2/17\" (what moves)");
    for (const json& c : j.at("of")) {
      std::vector<uint64_t> chain = req::OccurrenceChain(c, "of");
      if (std::find(sv->of.begin(), sv->of.end(), chain) != sv->of.end())
        throw std::runtime_error("SweptVolume `of` names " +
                                 req::OccurrenceChainText(chain) + " twice");
      sv->of.push_back(std::move(chain));
    }
    if (j.contains("frame"))
      sv->frame = req::OccurrenceChain(j.at("frame"), "frame");
    const auto length = [&](const char* key, bool& has, ExprValue& v) {
      const std::string k = key;
      if (!j.contains(k) && !j.contains(k + "_expr"))
        return;
      has = true;
      if (j.contains(k) && !j.at(k).is_number())
        throw std::runtime_error("SweptVolume " + k +
                                 " is a number (mm), not " + j.at(k).dump());
      v = j.value(k, 0.0);
      v.expr = ReadExprText(j, key);
    };
    length("clearance_mm", sv->hasClearance, sv->clearanceMm);
    length("resolution_mm", sv->hasResolution, sv->resolutionMm);
    if (j.contains("reference")) {
      if (!j.at("reference").is_boolean())
        throw std::runtime_error(
            "SweptVolume reference is true or false, not " +
            j.at("reference").dump());
      sv->reference = j.at("reference").get<bool>();
    }
    if (j.contains("snapshot")) {
      const json& snap = j.at("snapshot");
      if (!snap.is_object())
        throw std::runtime_error("SweptVolume snapshot is an object");
      readctx::RefuseUnknownKeys(
          snap, {"assembly_name", "asset", "source_key", "refusal"},
          "snapshot");
      sv->assemblyName = snap.value("assembly_name", std::string{});
      sv->refusal = snap.value("refusal", std::string{});
      if (snap.contains("asset")) {
        sv->asset = snap.at("asset").get<std::string>();
        if (!snap.contains("source_key") ||
            !inputhash::FromHex(snap.at("source_key").get<std::string>(),
                                sv->sourceKey) ||
            sv->asset != SweptVolumeFeature::AssetNameFor(sv->sourceKey))
          throw std::runtime_error(
              "SweptVolume '" + name +
              "': its snapshot's source_key does not name its asset");
      }
    }
    out = std::move(sv);
  } else if (type == "ConvexHull") { // v277
    if (!j.contains("sources"))
      throw std::runtime_error(
          "ConvexHull requires `sources` (a non-empty list of feature ids: "
          "bodies, sketches or frames)");
    std::vector<uint64_t> sources = UniqueIds(j.at("sources"), "sources");
    if (sources.empty())
      throw std::runtime_error(
          "ConvexHull: `sources` must be a non-empty list of feature ids");
    auto ch = std::make_unique<ConvexHullFeature>(name, std::move(sources));
    if (j.contains("reference")) {
      if (!j.at("reference").is_boolean())
        throw std::runtime_error("ConvexHull reference is true or false, not " +
                                 j.at("reference").dump());
      ch->reference = j.at("reference").get<bool>();
    }
    if (j.contains("deflection_mm") || j.contains("deflection_mm_expr")) {
      ch->hasDeflection = true;
      if (j.contains("deflection_mm") && !j.at("deflection_mm").is_number())
        throw std::runtime_error(
            "ConvexHull deflection_mm is a positive number (mm), not " +
            j.at("deflection_mm").dump());
      ch->deflectionMm = j.value("deflection_mm", 0.0);
      ch->deflectionMm.expr = ReadExprText(j, "deflection_mm");
      if (ch->deflectionMm.expr.empty() &&
          (!std::isfinite(ch->deflectionMm.value) ||
           ch->deflectionMm.value <= 0.0))
        throw std::runtime_error("ConvexHull deflection_mm must be positive");
    }
    out = std::move(ch);
  } else if (type == "Split") { // v39
    auto sp = std::make_unique<SplitFeature>(name, IdField(j, "body_id", true));
    // Refused, never read as a plane: "plne" or {"face": …} would otherwise
    // split along the XY plane and look like an answer.
    const json knifeJ = j.value("knife", json("plane"));
    if (!knifeJ.is_string() || (knifeJ != "face" && knifeJ != "plane"))
      throw std::runtime_error("unknown Split knife " + knifeJ.dump() +
                               " — one of \"plane\", \"face\"");
    if (knifeJ == "face") {
      sp->knife = SplitKnifeKind::Face;
      const json& fj = j.at("face");
      refKeys(fj, "face");
      sp->face = ElementRef{fj.at("feature_id").get<uint64_t>(),
                            fj.at("element").get<std::string>()};
    } else {
      sp->knife = SplitKnifeKind::Plane;
      sp->datumId = IdField(j, "datum_id", false);
      if (j.contains("base_plane"))
        sp->basePlane =
            PlaneTypeFromString(j.at("base_plane").get<std::string>());
      sp->offset = j.value("offset", 0.0);
      sp->offset.expr = ReadExprText(j, "offset");
    }
    out = std::move(sp);
  } else if (type == "Refine") { // v47
    out = std::make_unique<RefineFeature>(name, IdField(j, "body_id", true));
  } else if (type == "Fillet" || type == "Chamfer") { // v17
    RefuseElementQuery(j, type, "edges");
    std::vector<ElementRef> refs;
    for (const auto& ej : j.value("edges", json::array()))
      refs.push_back(pickedRef(ej, "edge"));
    auto fil = std::make_unique<FilletFeature>(
        name, std::move(refs), j.value("radius", 0.5),
        type == "Chamfer" ? EdgeBlendOp::Chamfer : EdgeBlendOp::Fillet);
    fil->radius.expr = ReadExprText(j, "radius");
    out = std::move(fil);
  } else if (type == "BaseFlange") { // v109
    auto bf = std::make_unique<BaseFlangeFeature>(
        name, IdField(j, "sketch_id", true), j.value("reversed", false));
    if (j.contains("regions"))
      bf->regions = j["regions"].get<std::vector<std::vector<uint32_t>>>();
    out = std::move(bf);
  } else if (type == "EdgeFlange") { // v109
    std::vector<ElementRef> picked;
    for (const auto& ej : j.value("edges", json::array()))
      picked.push_back(pickedRef(ej, "edge"));
    auto ef = std::make_unique<EdgeFlangeFeature>(name, std::move(picked),
                                                  j.value("length", 10.0),
                                                  j.value("angle_deg", 90.0));
    ef->length.expr = ReadExprText(j, "length");
    ef->angleDeg.expr = ReadExprText(j, "angle_deg");
    ef->radius = j.value("radius", 0.0);
    ef->radius.expr = ReadExprText(j, "radius");
    if (j.contains("position")) {
      const std::string v = j.at("position").get<std::string>();
      if (!FlangePositionFromString(v, ef->position))
        throw std::runtime_error("unknown flange position '" + v +
                                 "' (expected one of: " + FlangePositionList() +
                                 ")");
    }
    if (j.contains("length_mode")) {
      const std::string v = j.at("length_mode").get<std::string>();
      if (!FlangeLengthModeFromString(v, ef->lengthMode))
        throw std::runtime_error(
            "unknown flange length_mode '" + v +
            "' (expected one of: " + FlangeLengthModeList() + ")");
    }
    ef->offsetStart = j.value("offset_start", 0.0);
    ef->offsetStart.expr = ReadExprText(j, "offset_start");
    ef->offsetEnd = j.value("offset_end", 0.0);
    ef->offsetEnd.expr = ReadExprText(j, "offset_end");
    if (j.contains("relief")) {
      const std::string v = j.at("relief").get<std::string>();
      sheet::ReliefStyle style{};
      if (!sheet::ReliefStyleFromString(v, style))
        throw std::runtime_error(
            "unknown relief style '" + v +
            "' (expected one of: " + sheet::ReliefStyleList() + ")");
      ef->reliefStyle = style;
    }
    if (j.contains("corners")) { // v113
      const std::string v = j.at("corners").get<std::string>();
      if (v == "closed")
        ef->closedCorners = true;
      else if (v != "open")
        throw std::runtime_error("unknown flange corners '" + v +
                                 "' (expected one of: open, closed)");
    }
    out = std::move(ef);
  } else if (type == "FlatPattern") { // v110
    auto fp =
        std::make_unique<FlatPatternFeature>(name, IdField(j, "body_id", true));
    if (j.contains("fixed_face")) {
      const auto& fj = j.at("fixed_face");
      refKeys(fj, "fixed_face");
      fp->fixedFace = ElementRef{fj.value("feature_id", uint64_t{0}),
                                 fj.value("element", std::string{})};
    }
    out = std::move(fp);
  } else if (type == "Unfold") { // v111
    auto uf =
        std::make_unique<UnfoldFeature>(name, IdField(j, "body_id", true));
    if (j.contains("fixed_face")) {
      const auto& fj = j.at("fixed_face");
      refKeys(fj, "fixed_face");
      uf->fixedFace = ElementRef{fj.value("feature_id", uint64_t{0}),
                                 fj.value("element", std::string{})};
    }
    uf->bendFeatures = j.value("bends", std::vector<uint64_t>{});
    out = std::move(uf);
  } else if (type == "Refold") { // v111
    out = std::make_unique<RefoldFeature>(name, IdField(j, "unfold_id", true));
  } else if (type == "Hem") { // v112
    std::vector<ElementRef> picked;
    for (const auto& ej : j.value("edges", json::array()))
      picked.push_back(pickedRef(ej, "edge"));
    auto hm = std::make_unique<HemFeature>(name, std::move(picked),
                                           j.value("length", 5.0));
    hm->length.expr = ReadExprText(j, "length");
    if (j.contains("kind")) {
      const std::string v = j.at("kind").get<std::string>();
      if (!HemKindFromString(v, hm->kind))
        throw std::runtime_error("unknown hem kind '" + v +
                                 "' (expected one of: " + HemKindList() + ")");
    }
    hm->gap = j.value("gap", 0.0);
    hm->gap.expr = ReadExprText(j, "gap");
    hm->outside = j.value("outside", false);
    hm->offsetStart = j.value("offset_start", 0.0); // v116
    hm->offsetStart.expr = ReadExprText(j, "offset_start");
    hm->offsetEnd = j.value("offset_end", 0.0);
    hm->offsetEnd.expr = ReadExprText(j, "offset_end");
    out = std::move(hm);
  } else if (type == "Jog") { // v112
    auto jg = std::make_unique<JogFeature>(name, IdField(j, "sketch_id", true),
                                           j.value("height", 5.0));
    jg->height.expr = ReadExprText(j, "height");
    jg->angleDeg = j.value("angle_deg", 90.0);
    jg->angleDeg.expr = ReadExprText(j, "angle_deg");
    jg->flip = j.value("flip", false);
    out = std::move(jg);
  } else if (type == "Fold") { // v236
    auto fo =
        std::make_unique<FoldFeature>(name, IdField(j, "sketch_id", true));
    fo->angleDeg = j.value("angle_deg", 90.0);
    fo->angleDeg.expr = ReadExprText(j, "angle_deg");
    fo->radius = j.value("radius_mm", 0.0);
    fo->radius.expr = ReadExprText(j, "radius_mm");
    if (j.contains("position")) {
      const std::string v = j.at("position").get<std::string>();
      if (!FoldPositionFromString(v, fo->position))
        throw std::runtime_error("unknown fold position '" + v +
                                 "' (expected one of: " + FoldPositionList() +
                                 ")");
    }
    if (j.contains("side")) {
      const std::string v = j.at("side").get<std::string>();
      if (!FoldSideFromString(v, fo->side))
        throw std::runtime_error("unknown fold side '" + v +
                                 "' (expected one of: " + FoldSideList() + ")");
    }
    if (j.contains("side_at_mm")) {
      const json& at = j.at("side_at_mm");
      if (!at.is_array() || at.size() != 2 || !at[0].is_number() ||
          !at[1].is_number())
        throw std::runtime_error("side_at_mm is a point in the sketch's plane, "
                                 "[x, y] in mm");
      // The point decides, over any side it arrives with: modify_feature
      // merges it into the stored spec, which already holds the side it is
      // there to change.
      fo->sideAt = glm::dvec2(at[0].get<double>(), at[1].get<double>());
      fo->side = FoldSide::Unset;
    }
    fo->reverse = j.value("reverse", false);
    out = std::move(fo);
  } else if (type == "CornerRelief") { // v113
    auto cr = std::make_unique<CornerReliefFeature>(
        name, IdField(j, "body_id", true));
    if (j.contains("style")) {
      const std::string v = j.at("style").get<std::string>();
      if (!CornerReliefStyleFromString(v, cr->style))
        throw std::runtime_error(
            "unknown corner relief style '" + v +
            "' (expected one of: " + CornerReliefStyleList() + ")");
    }
    cr->size = j.value("size", 0.0);
    cr->size.expr = ReadExprText(j, "size");
    out = std::move(cr);
  } else if (type == "Opening") { // v283
    auto op = std::make_unique<OpeningFeature>(name);
    const json& owner = j.at("owner");
    readctx::RefuseUnknownKeys(owner, {"assembly"}, "opening owner");
    op->assembly = owner.at("assembly").get<uint64_t>();
    op->bodyId = IdField(j, "body_id", true);
    op->key = j.value("key", uint64_t{0});
    op->cuts = OpeningCutsFromJson(j.at("cuts"));
    out = std::move(op);
  } else if (type == "NormalCut") { // v114
    auto nc =
        std::make_unique<NormalCutFeature>(name, IdField(j, "sketch_id", true));
    nc->bodyId = IdField(j, "body_id", false);
    if (j.contains("regions"))
      nc->regions = j["regions"].get<std::vector<std::vector<uint32_t>>>();
    out = std::move(nc);
  } else if (type == "Shell") { // v20
    RefuseElementQuery(j, type, "open_faces");
    std::vector<ElementRef> faces;
    for (const auto& ej : j.value("open_faces", json::array()))
      faces.push_back(pickedRef(ej, "open face"));
    auto sh = std::make_unique<ShellFeature>(name, IdField(j, "body_id", true),
                                             std::move(faces),
                                             j.value("thickness", 1.0));
    sh->thickness.expr = ReadExprText(j, "thickness");
    out = std::move(sh);
  } else if (type == "Loft") { // v20
    std::vector<uint64_t> ids;
    for (const auto& idj : j.value("sketch_ids", json::array()))
      ids.push_back(idj.get<uint64_t>());
    auto lo = std::make_unique<LoftFeature>(
        name, std::move(ids),
        ExtrudeModeFromString(j.value("mode", "new_body")));
    lo->pathId = IdField(j, "path_id", false);   // v45
    lo->guideId = IdField(j, "guide_id", false); // v45
    out = std::move(lo);
  } else if (type == "Sweep") { // v20
    auto sw = std::make_unique<SweepFeature>(
        name, IdField(j, "profile_id", true), IdField(j, "path_id", true),
        ExtrudeModeFromString(j.value("mode", "new_body")));
    sw->guideId = IdField(j, "guide_id", false);                 // v44
    const std::string fr = j.value("frame", "corrected_frenet"); // v43
    if (fr != "frenet" && fr != "fixed" && fr != "corrected_frenet")
      throw std::runtime_error("unknown sweep frame '" + fr +
                               "' (expected one of: corrected_frenet, "
                               "frenet, fixed)");
    sw->frame = fr == "frenet"  ? SweepFrame::Frenet
                : fr == "fixed" ? SweepFrame::Fixed
                                : SweepFrame::CorrectedFrenet;
    out = std::move(sw);
  } else if (type == "Pipe") { // v43
    auto pi = std::make_unique<PipeFeature>(
        name, IdField(j, "path_id", true), j.value("outer_diameter", 2.0),
        j.value("wall_thickness", 0.0),
        ExtrudeModeFromString(j.value("mode", "new_body")));
    pi->outerDiameter.expr = ReadExprText(j, "outer_diameter");
    pi->wallThickness.expr = ReadExprText(j, "wall_thickness");
    out = std::move(pi);
  } else if (type == "Rib") { // v36
    auto rb = std::make_unique<RibFeature>(
        name, IdField(j, "sketch_id", true), j.value("thickness", 1.0),
        j.value("flip", false), IdField(j, "body_id", false));
    rb->thickness.expr = ReadExprText(j, "thickness");
    out = std::move(rb);
  } else if (type == "Thread") { // v36
    const json& fj = j.at("face");
    ElementRef threadFace = pickedRef(fj, "face");
    if (!fj.contains("feature_id") || !fj.contains("element"))
      throw std::runtime_error("Thread '" + name +
                               "': face needs feature_id and element");
    // An absent pitch is the table's for a table designation and NONE for a
    // custom one -- refused at regeneration, never a made-up 1.25. A given
    // one that is not the table's is refused there too, naming the row's
    // (docs/modeling/holes-and-threads.md#thread).
    const std::string designation = j.value("designation", std::string{});
    if (j.contains("pitch") && !j.at("pitch").is_number())
      throw std::runtime_error("Thread '" + name +
                               "': pitch must be a number of mm");
    double pitch = 0.0;
    if (j.contains("pitch"))
      pitch = j.at("pitch").get<double>();
    else if (const auto row = threads::Lookup(designation))
      pitch = row->pitch;
    auto th = std::make_unique<ThreadFeature>(name, std::move(threadFace),
                                              designation, pitch);
    th->threadClass = j.value("thread_class", std::string{});
    th->length = j.value("length", 0.0);
    th->length.expr = ReadExprText(j, "length");
    th->modeled = j.value("modeled", false);
    // v140. A hand we do not know is refused: read as right-handed, a left
    // thread would load, look right and never go on its bolt.
    const std::string hand = j.value("hand", std::string("right"));
    if (hand != "right" && hand != "left")
      throw std::runtime_error("Thread '" + name + "': unknown hand '" + hand +
                               "' (accepted: right, left)");
    th->rightHanded = hand == "right";
    // v173. Out of range is the feature's error at regeneration, which
    // names the range; a value that is not a number is refused here.
    if (j.contains("flank_angle_deg") && !j.at("flank_angle_deg").is_number())
      throw std::runtime_error("Thread '" + name +
                               "': flank_angle_deg must be a number of "
                               "degrees");
    th->flankDeg = j.value("flank_angle_deg", 30.0);
    th->flankDeg.expr = ReadExprText(j, "flank_angle_deg"); // v222
    th->pitch.expr = ReadExprText(j, "pitch");
    th->allowEngagement = j.value("allow_engagement", false);
    th->minimumEngagement = j.value("minimum_engagement", 0.0);
    th->minimumEngagement.expr = ReadExprText(j, "minimum_engagement");
    out = std::move(th);
  } else if (type == "CamProfile") { // v198
    ElementRef face;
    if (j.contains("face")) {
      const json& fj = j.at("face");
      refKeys(fj, "face");
      face = {fj.at("feature_id").get<uint64_t>(),
              fj.at("element").get<std::string>()};
    }
    auto cp = std::make_unique<CamProfileFeature>(name, face);
    cp->frameId = j.value("frame", uint64_t{0});
    cp->baseRadius = j.value("base_radius_mm", 0.0);
    cp->baseRadius.expr = ReadExprText(j, "base_radius_mm");
    cp->width = j.value("width_mm", 0.0);
    cp->width.expr = ReadExprText(j, "width_mm");
    const auto oneOf = [&](const char* key, const std::string& v,
                           std::initializer_list<const char*> ok) {
      std::string list;
      for (const char* o : ok) {
        if (v == o)
          return;
        list += (list.empty() ? "" : ", ") + std::string(o);
      }
      throw std::runtime_error("CamProfile '" + name + "': unknown " + key +
                               " '" + v + "' (accepted: " + list + ")");
    };
    const std::string turn = j.value("turn", std::string("ccw"));
    oneOf("turn", turn, {"ccw", "cw"});
    cp->ccw = turn == "ccw";
    const std::string body = j.value("body", std::string("new"));
    oneOf("body", body, {"new", "add"});
    cp->newBody = body == "new";
    if (j.contains("follower")) {
      const json& fj = j.at("follower");
      readctx::RefuseUnknownKeys(
          fj,
          {"kind", "motion", "radius_mm", "offset_mm", "pivot_mm", "arm_mm",
           "radius_mm_expr", "offset_mm_expr", "pivot_mm_expr", "arm_mm_expr"},
          "CamProfile follower");
      cammech::FollowerSpec f;
      const std::string kind = fj.at("kind").get<std::string>();
      oneOf("follower kind", kind, {"roller", "flat", "knife"});
      f.kind = kind == "roller" ? cammech::FollowerKind::Roller
               : kind == "flat" ? cammech::FollowerKind::Flat
                                : cammech::FollowerKind::Knife;
      const std::string motion = fj.value("motion", std::string("slide"));
      oneOf("follower motion", motion, {"slide", "turn"});
      f.motion = motion == "turn" ? cammech::FollowerMotion::Turn
                                  : cammech::FollowerMotion::Slide;
      f.radiusMm = fj.value("radius_mm", 0.0);
      if (f.motion == cammech::FollowerMotion::Slide) {
        for (const char* k : {"pivot_mm", "arm_mm"})
          if (fj.contains(k))
            throw std::runtime_error("CamProfile '" + name + "': " + k +
                                     " is a turning follower's (motion: "
                                     "turn)");
        f.offsetMm = fj.value("offset_mm", 0.0);
      } else {
        if (fj.contains("offset_mm"))
          throw std::runtime_error("CamProfile '" + name +
                                   "': offset_mm is a sliding follower's");
        if (!fj.contains("pivot_mm") || !fj.contains("arm_mm"))
          throw std::runtime_error("CamProfile '" + name +
                                   "': a turning follower needs pivot_mm "
                                   "[x, y] and arm_mm");
        const json& pv = fj.at("pivot_mm");
        if (!pv.is_array() || pv.size() != 2)
          throw std::runtime_error("CamProfile '" + name +
                                   "': pivot_mm is [x, y] in the cam's plane");
        f.pivotXMm = pv.at(0).get<double>();
        f.pivotYMm = pv.at(1).get<double>();
        f.armMm = fj.at("arm_mm").get<double>();
      }
      cp->follower = f;
      cp->followerSet = true;
      CamProfileFeature::FollowerExprs& fx = cp->followerExpr; // v224
      fx.radius = ReadExprText(fj, "radius_mm");
      if (f.motion == cammech::FollowerMotion::Slide) {
        fx.offset = ReadExprText(fj, "offset_mm");
      } else {
        fx.pivot = ReadVec2Exprs(fj, "pivot_mm");
        fx.arm = ReadExprText(fj, "arm_mm");
      }
    }
    const bool turns =
        cp->followerSet && cp->follower.motion == cammech::FollowerMotion::Turn;
    for (const json& pt : j.value("lift", json::array())) {
      if (!pt.is_array() || pt.size() != 2)
        throw std::runtime_error("CamProfile '" + name +
                                 "': lift is [[angle_deg, lift], ...]");
      cp->motion.lift.emplace_back(pt.at(0).get<double>(),
                                   pt.at(1).get<double>());
    }
    if (j.contains("lift_expr")) { // v224
      const json& le = j.at("lift_expr");
      if (!le.is_array() || le.size() != cp->motion.lift.size())
        throw std::runtime_error("CamProfile '" + name +
                                 "': lift_expr is one [angle, lift] pair of "
                                 "texts per lift entry");
      for (const json& e : le) {
        if (!e.is_array() || e.size() != 2)
          throw std::runtime_error("CamProfile '" + name +
                                   "': a lift_expr entry is [angle, lift] "
                                   "texts, not " +
                                   e.dump());
        cp->liftExpr.push_back({ExprTextFromJson(e[0], "lift_expr"),
                                ExprTextFromJson(e[1], "lift_expr")});
      }
    }
    for (const json& sj : j.value("segments", json::array())) {
      readctx::RefuseUnknownKeys(sj,
                                 {"to_deg", "rise_mm", "rise_deg", "law",
                                  "to_deg_expr", "rise_mm_expr",
                                  "rise_deg_expr"},
                                 "CamProfile segment");
      cammech::Segment sg;
      const std::string law = sj.at("law").get<std::string>();
      if (!cammech::LawFromName(law, &sg.law))
        throw std::runtime_error("CamProfile '" + name + "': unknown law '" +
                                 law + "' (accepted: " + cammech::kLawNames +
                                 ")");
      sg.toDeg = sj.at("to_deg").get<double>();
      const char* want = turns ? "rise_deg" : "rise_mm";
      const char* other = turns ? "rise_mm" : "rise_deg";
      if (sj.contains(other))
        throw std::runtime_error("CamProfile '" + name + "': this follower " +
                                 (turns ? "TURNS: its rise is rise_deg"
                                        : "SLIDES: its rise is "
                                          "rise_mm") +
                                 ", not " + other);
      if (sj.contains(std::string(other) + "_expr"))
        throw std::runtime_error("CamProfile '" + name +
                                 "': this follower's "
                                 "rise is " +
                                 want + ", not " + other);
      sg.rise = sj.value(want, 0.0);
      cp->motion.segments.push_back(sg);
      cp->segmentExpr.push_back(
          {ReadExprText(sj, "to_deg"), ReadExprText(sj, want)}); // v224
    }
    if (!cp->motion.lift.empty() || !cp->motion.segments.empty())
      if (std::string why = cammech::MotionError(
              cp->motion,
              cp->followerSet ? cp->follower : cammech::FollowerSpec{});
          !why.empty())
        throw std::runtime_error("CamProfile '" + name + "': " + why);
    out = std::move(cp);
  } else if (type == "Worm" || type == "WormWheel") { // v146
    const json& fj = j.at("face");
    refKeys(fj, "face");
    const ElementRef face{fj.at("feature_id").get<uint64_t>(),
                          fj.at("element").get<std::string>()};
    // A hand we do not know is refused, never read as right: a left worm
    // made right meshes with nothing it was drawn for.
    const std::string hand = j.value("hand", std::string("right"));
    if (hand != "right" && hand != "left")
      throw std::runtime_error(type + " '" + name + "': unknown hand '" + hand +
                               "' (accepted: right, left)");
    if (type == "Worm") {
      auto wo = std::make_unique<WormFeature>(name, face);
      wo->module = j.value("module", 0.0);
      wo->module.expr = ReadExprText(j, "module");
      ReadExpr(j, "starts", wo->starts);
      ReadExpr(j, "pressure_angle_deg", wo->pressureDeg);
      wo->rightHanded = hand == "right";
      ReadExpr(j, "backlash", wo->backlash);
      ReadExpr(j, "length", wo->length);
      out = std::move(wo);
    } else {
      auto ww = std::make_unique<WormWheelFeature>(name, face);
      ww->module = j.value("module", 0.0);
      ww->module.expr = ReadExprText(j, "module");
      ReadExpr(j, "teeth", ww->teeth);
      ReadExpr(j, "starts", ww->starts);
      ReadExpr(j, "worm_diameter", ww->wormDiameter);
      ReadExpr(j, "pressure_angle_deg", ww->pressureDeg);
      ww->rightHanded = hand == "right";
      out = std::move(ww);
    }
  } else if (type == "Hole") { // v21
    const HoleKind kind =
        HoleKindFromString(j.value("hole_kind", std::string("simple")));
    // A counterbore's fields on a hole that is not one (or a countersink's)
    // would be read and silently dropped: refused, naming the kind that takes
    // them. The writer only emits the fields of the hole's own kind.
    const auto refuseOther = [&](const char* prefix, HoleKind owner,
                                 const char* ownerName) {
      if (kind == owner)
        return;
      for (const char* suffix :
           {"diameter", "depth", "diameter_expr", "depth_expr"})
        if (j.contains(std::string(prefix) + suffix))
          throw std::runtime_error(
              std::string(prefix) + suffix + " belongs to a " + ownerName +
              " hole; this hole's hole_kind is " + HoleKindToString(kind));
    };
    refuseOther("cb_", HoleKind::Counterbore, "counterbore");
    refuseOther("cs_", HoleKind::Countersink, "countersink");
    // The centres: a sketch's, or a HolePattern's (v270). One of the two.
    if (j.contains("sketch_id") && j.contains("pattern"))
      throw std::runtime_error("a Hole stands on a sketch_id or a pattern, "
                               "not both");
    if (!j.contains("sketch_id") && !j.contains("pattern"))
      throw std::runtime_error("a Hole names its centres: sketch_id (a "
                               "sketch) or pattern (a HolePattern)");
    auto ho = std::make_unique<HoleFeature>(
        name, IdField(j, "sketch_id", false), kind, j.value("diameter", 1.0),
        j.value("depth", 1.0));
    ho->patternId = IdField(j, "pattern", false);
    ho->diameter.expr = ReadExprText(j, "diameter");
    ho->depth.expr = ReadExprText(j, "depth");
    ho->through = j.value("through", false);
    ReadExpr(j, "cb_diameter", ho->cbDiameter);
    ReadExpr(j, "cb_depth", ho->cbDepth);
    ReadExpr(j, "cs_diameter", ho->csDiameter);
    ReadExpr(j, "cs_depth", ho->csDepth);
    if (j.contains("fit")) { // v71
      const auto& fit = j.at("fit");
      readctx::RefuseUnknownKeys(fit, {"thread", "kind", "pitch", "pitch_expr"},
                                 "fit");
      // A fit is written with its thread; one without is not written back
      // -- except on a pattern, whose thread it then takes.
      if (fit.value("thread", std::string{}).empty() && ho->patternId == 0)
        throw std::runtime_error("a hole's fit names its thread");
      if (ho->patternId != 0 && !fit.contains("kind"))
        throw std::runtime_error("a hole's fit on a pattern names its kind: "
                                 "close, normal, loose or tapped");
      ho->fitThread = fit.value("thread", std::string{});
      ho->fitKind = fit.value("kind", std::string("normal"));
      ho->fitPitch = fit.value("pitch", 0.0);
      ho->fitPitch.expr = ReadExprText(fit, "pitch");
    }
    // v148: the drill's point and a tapped fit's thread depth. Absent is
    // derived; a value Execute cannot use is its error, not a substitute.
    // Each is written only when it is above 0 (0 is absent): a negative
    // one would be dropped by the next save, and the hole would take the
    // derived value with no word.
    for (const char* key : {"drill_point_deg", "thread_depth"})
      if (j.contains(key) && j.at(key).get<double>() < 0.0)
        throw std::runtime_error(std::string("Hole ") + key + " " +
                                 j.at(key).dump() +
                                 " is below 0; leave it out to have it "
                                 "derived");
    ho->pointAngleDeg = j.value("drill_point_deg", 0.0);
    ho->pointAngleDeg.expr = ReadExprText(j, "drill_point_deg");
    ho->threadDepth = j.value("thread_depth", 0.0);
    ho->threadDepth.expr = ReadExprText(j, "thread_depth");
    if (j.contains("printed")) { // v183: a teardrop's roof
      const std::string name = j.at("printed").get<std::string>();
      const auto printed = HolePrintedFromName(name);
      if (!printed)
        throw std::runtime_error(
            "printed \"" + name +
            "\" is not how a hole prints; accepted: " + HolePrintedNames());
      ho->printed = *printed;
    }
    out = std::move(ho);
  } else if (type == "HolePattern") { // v270
    auto hp = std::make_unique<HolePatternFeature>(name);
    const json& anchor = j.at("anchor");
    if (!anchor.is_object())
      throw std::runtime_error("HolePattern anchor is {face: {feature_id, "
                               "element}} or {frame: id}");
    readctx::RefuseUnknownKeys(anchor, {"face", "frame"}, "HolePattern anchor");
    if (anchor.contains("face") == anchor.contains("frame"))
      throw std::runtime_error("HolePattern anchor is ONE of {face: "
                               "{feature_id, element}} or {frame: id}");
    if (anchor.contains("face")) {
      const json& fj = anchor.at("face");
      readctx::RefuseUnknownKeys(fj, {"feature_id", "element"},
                                 "HolePattern anchor face");
      hp->face = {IdField(fj, "feature_id", true),
                  fj.at("element").get<std::string>()};
    } else {
      if (anchor.at("frame").is_string())
        throw std::runtime_error(
            "HolePattern anchor frame '" +
            anchor.at("frame").get<std::string>() +
            "' is a name; a document stores the frame's id");
      hp->frameId = IdField(anchor, "frame", true);
      if (hp->frameId == 0)
        throw std::runtime_error("HolePattern anchor frame 0 is no frame");
    }
    if (j.contains("origin_mm")) {
      const json& o = j.at("origin_mm");
      if (!o.is_array() || o.size() != 2 || !o[0].is_number() ||
          !o[1].is_number())
        throw std::runtime_error("HolePattern origin_mm is [u, v] in mm");
      hp->origin[0] = o[0].get<double>();
      hp->origin[1] = o[1].get<double>();
    }
    hp->originExpr = ReadVec2Exprs(j, "origin_mm");
    ReadExpr(j, "rotation_deg", hp->rotationDeg);
    // v271: a copy of another part's pattern
    // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
    if (!j.contains("source")) {
      for (const char* k : {"source_name", "facing", "follow", "snapshot"})
        if (j.contains(k))
          throw std::runtime_error(std::string("HolePattern ") + k +
                                   " belongs to a copy, and this pattern has "
                                   "no source {part, pattern}");
    } else {
      const json& src = j.at("source");
      if (!src.is_object() || !src.contains("part") || !src.contains("pattern"))
        throw std::runtime_error("HolePattern source is {part: <part id>, "
                                 "pattern: <its HolePattern's id>}");
      readctx::RefuseUnknownKeys(src, {"part", "pattern"},
                                 "HolePattern source");
      for (const char* k :
           {"sketch_id", "points_mm", "points_mm_expr", "thread"})
        if (j.contains(k))
          throw std::runtime_error(
              std::string("HolePattern with a source takes its holes and "
                          "thread from it; ") +
              k +
              " is refused beside source (a pattern is a layout or a "
              "copy, not both)");
      hp->copy = true;
      hp->sourcePart = IdField(src, "part", true);
      hp->sourcePattern = IdField(src, "pattern", true);
      if (hp->sourcePattern == 0)
        throw std::runtime_error("HolePattern source pattern 0 is no pattern");
      hp->sourceName = j.value("source_name", std::string{});
      if (j.contains("follow")) {
        if (!j.at("follow").is_boolean())
          throw std::runtime_error("HolePattern follow is true or false");
        hp->follow = j.at("follow").get<bool>();
      }
      if (j.contains("facing")) {
        const json& fa = j.at("facing");
        const std::string v =
            fa.is_string() ? fa.get<std::string>() : fa.dump();
        if (v == "opposed")
          hp->facing = HolePatternFeature::Facing::Opposed;
        else if (v == "same")
          hp->facing = HolePatternFeature::Facing::Same;
        else
          throw std::runtime_error("HolePattern facing \"" + v +
                                   "\" is not how two anchors meet; "
                                   "accepted: opposed, same");
      }
      if (hp->face.IsSet()) {
        // Where the layout lands on a large face is the design decision; no
        // default derives from the part alone.
        for (const char* k : {"origin_mm", "rotation_deg"})
          if (!j.contains(k))
            throw std::runtime_error(
                std::string("HolePattern copy on a face needs ") + k +
                ": where the source's layout lands on this face is the "
                "design's to say (derive_pattern reads it off where the "
                "parts stand)");
        // A face meets its source face to face: opposed is the only way,
        // so it is what a face copy says (Execute refuses `same` on one).
        if (!hp->facing)
          hp->facing = HolePatternFeature::Facing::Opposed;
      } else if (!hp->facing) {
        throw std::runtime_error(
            "HolePattern copy on a Frame needs facing: opposed (the Frame's Z "
            "points out of this part toward the source) or same (both parts "
            "carry this Frame)");
      }
      if (j.contains("snapshot")) {
        const json& snap = j.at("snapshot");
        if (!snap.is_object())
          throw std::runtime_error("HolePattern snapshot is {holes, thread?, "
                                   "source_key?}");
        readctx::RefuseUnknownKeys(snap, {"holes", "thread", "source_key"},
                                   "HolePattern snapshot");
        for (const json& h : snap.value("holes", json::array())) {
          if (!h.is_object())
            throw std::runtime_error("HolePattern snapshot hole " + h.dump() +
                                     " is not {id, u_mm, v_mm}");
          readctx::RefuseUnknownKeys(h, {"id", "u_mm", "v_mm"},
                                     "HolePattern snapshot hole");
          if (!h.contains("u_mm") || !h.at("u_mm").is_number() ||
              !h.contains("v_mm") || !h.at("v_mm").is_number())
            throw std::runtime_error("HolePattern snapshot hole " + h.dump() +
                                     " is not {id, u_mm, v_mm}");
          HolePatternFeature::SnapshotHole sh;
          sh.id = static_cast<uint32_t>(IdField(h, "id", true));
          sh.uv = {h.at("u_mm").get<double>(), h.at("v_mm").get<double>()};
          hp->snapshot.push_back(sh);
        }
        if (snap.contains("thread")) {
          if (!snap.at("thread").is_string())
            throw std::runtime_error("HolePattern snapshot thread is a size "
                                     "(\"M5\")");
          hp->thread = snap.at("thread").get<std::string>();
        }
        if (snap.contains("source_key") &&
            (!snap.at("source_key").is_string() ||
             !inputhash::FromHex(snap.at("source_key").get<std::string>(),
                                 hp->sourceKey)))
          throw std::runtime_error("HolePattern '" + name + "': source_key " +
                                   snap.at("source_key").dump() +
                                   " is not 0x and 16 hex digits");
      }
    }
    if (hp->copy) {
      // the holes are the snapshot's
    } else if (j.contains("sketch_id") && j.contains("points_mm"))
      throw std::runtime_error("HolePattern's holes are a sketch_id or "
                               "points_mm, not both");
    if (!hp->copy && !j.contains("sketch_id") && !j.contains("points_mm"))
      throw std::runtime_error("HolePattern names its holes: sketch_id (a "
                               "sketch on the anchor) or points_mm [[u, v], "
                               "...]");
    hp->sketchId = IdField(j, "sketch_id", false);
    if (j.contains("sketch_id") && hp->sketchId == 0)
      throw std::runtime_error("HolePattern sketch_id 0 is no sketch");
    if (j.contains("points_mm")) {
      const json& pts = j.at("points_mm");
      if (!pts.is_array())
        throw std::runtime_error("HolePattern points_mm is [[u, v], ...] in "
                                 "mm");
      for (const json& p : pts) {
        if (!p.is_array() || p.size() != 2 || !p[0].is_number() ||
            !p[1].is_number())
          throw std::runtime_error("HolePattern points_mm entry " + p.dump() +
                                   " is not [u, v] in mm");
        hp->points.push_back({p[0].get<double>(), p[1].get<double>()});
      }
      hp->pointExprs.assign(hp->points.size(), Vec2Exprs{});
      if (j.contains("points_mm_expr")) {
        const json& t = j.at("points_mm_expr");
        if (!t.is_array() || t.size() != hp->points.size())
          throw std::runtime_error(
              "HolePattern points_mm_expr is one [su, sv] "
              "per point of points_mm, \"\" for a literal");
        for (size_t i = 0; i < t.size(); i++) {
          if (!t[i].is_array() || t[i].size() != 2)
            throw std::runtime_error("HolePattern points_mm_expr entry " +
                                     t[i].dump() + " is not [su, sv]");
          for (int k = 0; k < 2; k++)
            hp->pointExprs[i][k] = ExprTextFromJson(t[i][k], "points_mm_expr");
        }
      }
    }
    if (j.contains("thread")) {
      if (!j.at("thread").is_string() ||
          j.at("thread").get<std::string>().empty())
        throw std::runtime_error("HolePattern thread is a size the clearance "
                                 "table carries (\"M5\"), or left out");
      hp->thread = j.at("thread").get<std::string>();
    }
    out = std::move(hp);
  } else if (type == "DeleteFace") { // v192
    auto del = std::make_unique<DeleteFaceFeature>(
        name, IdField(j, "body_id", true), std::vector<ElementRef>{});
    del->faces =
        DirectFacesFromJson(j.value("faces", json::array()), del->fingerprints);
    out = std::move(del);
  } else if (type == "OffsetFace") { // v192
    auto off = std::make_unique<OffsetFaceFeature>(
        name, IdField(j, "body_id", true), std::vector<ElementRef>{},
        j.value("distance_mm", 1.0));
    off->faces =
        DirectFacesFromJson(j.value("faces", json::array()), off->fingerprints);
    off->distance.expr = ReadExprText(j, "distance_mm");
    out = std::move(off);
  } else if (type == "MoveFace") { // v192
    glm::dvec3 t(0.0);
    if (j.contains("translate_mm")) {
      const json& v = j.at("translate_mm");
      if (!v.is_array() || v.size() != 3)
        throw std::runtime_error("MoveFace translate_mm is [x, y, z] in mm");
      t = {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
    }
    auto mv = std::make_unique<MoveFaceFeature>(
        name, IdField(j, "body_id", true), std::vector<ElementRef>{}, t);
    mv->faces =
        DirectFacesFromJson(j.value("faces", json::array()), mv->fingerprints);
    if (j.contains("translate_mm_expr")) {
      const json& e = j.at("translate_mm_expr");
      if (!e.is_array() || e.size() != 3)
        throw std::runtime_error(
            "MoveFace translate_mm_expr is three expressions, \"\" for none");
      for (int a = 0; a < 3; a++)
        mv->translateExpr[a] = ExprTextFromJson(e[a], "translate_mm_expr");
    }
    mv->rotateDeg = j.value("rotate_deg", 0.0);
    mv->rotateDeg.expr = ReadExprText(j, "rotate_deg");
    if (j.contains("axis"))
      mv->axis = AxisRefFromJson(j.at("axis"));
    out = std::move(mv);
  } else if (type == "ReplaceFace") { // v192
    directedit::Fingerprints prints;
    const ElementRef face = j.contains("face")
                                ? DirectFaceFromJson(j.at("face"), prints)
                                : ElementRef{};
    auto rp = std::make_unique<ReplaceFaceFeature>(
        name, IdField(j, "body_id", true), face);
    if (j.contains("target")) {
      const json& t = j.at("target");
      if (!t.is_object())
        throw std::runtime_error(
            "ReplaceFace target is {kind: plane|sketch|face, ...}");
      const std::string kind = t.value("kind", std::string{});
      if (kind == "plane") {
        // One or the other, as the writer writes it: with both, the save
        // kept the datum and dropped the base plane with no word.
        readctx::RefuseUnknownKeys(t, {"kind", "datum_id", "base_plane"},
                                   "ReplaceFace plane target");
        if (t.contains("datum_id") && t.contains("base_plane"))
          throw std::runtime_error(
              "ReplaceFace plane target names a datum_id and a base_plane; "
              "it is one or the other");
        rp->targetKind = ReplaceTargetKind::Plane;
        rp->targetId = IdField(t, "datum_id", false);
        rp->basePlane = PlaneTypeFromString(t.value("base_plane", "xy"));
      } else if (kind == "sketch") {
        readctx::RefuseUnknownKeys(t, {"kind", "sketch_id"},
                                   "ReplaceFace sketch target");
        rp->targetKind = ReplaceTargetKind::Sketch;
        rp->targetId = IdField(t, "sketch_id", true);
      } else if (kind == "face") {
        readctx::RefuseUnknownKeys(t, {"kind", "face"},
                                   "ReplaceFace face target");
        rp->targetKind = ReplaceTargetKind::Face;
        rp->targetFace = DirectFaceFromJson(t.at("face"), prints);
      } else {
        throw std::runtime_error("ReplaceFace target kind \"" + kind +
                                 "\" is not one; accepted: plane, sketch, "
                                 "face");
      }
    }
    rp->fingerprints = std::move(prints);
    out = std::move(rp);
  } else if (type == "Draft") { // v22
    RefuseElementQuery(j, type, "faces");
    std::vector<ElementRef> refs;
    for (const auto& ej : j.value("faces", json::array()))
      refs.push_back(pickedRef(ej, "face"));
    auto dr = std::make_unique<DraftFeature>(
        name, IdField(j, "body_id", true), std::move(refs),
        j.value("angle_deg", 5.0),
        PlaneTypeFromString(j.value("neutral_plane", "xy")));
    dr->angleDeg.expr = ReadExprText(j, "angle");
    out = std::move(dr);
  } else if (type == "Cope") {
    std::vector<uint64_t> against = UniqueIds(j.at("against"), "against");
    std::vector<uint64_t> mitre;
    if (j.contains("mitre"))
      mitre = UniqueIds(j.at("mitre"), "mitre");
    auto cope =
        std::make_unique<CopeFeature>(name, IdField(j, "member_id", true),
                                      std::move(against), std::move(mitre));
    cope->gap = j.value("gap", 0.0);
    cope->gap.expr = ReadExprText(j, "gap");
    // Through the common tail below like every other type: an early return
    // here loaded a Cope without its id, material or appearance.
    out = std::move(cope);
  } else if (type == "Pattern") {
    const bool many = j.contains("sources") || j.value("all_bodies", false);
    auto pat = std::make_unique<PatternFeature>(
        name, PatternKindFromString(j.at("kind").get<std::string>()),
        IdField(j, "source_id", !many));
    if (j.contains("sources"))
      pat->sources = UniqueIds(j.at("sources"), "sources");
    pat->allBodies = j.value("all_bodies", false);
    if (many && pat->kind != PatternKind::Mirror)
      throw std::runtime_error(
          "Pattern: `sources` and `all_bodies` are a mirror's (kind: "
          "mirror); a linear or circular pattern repeats one source_id");
    if (int(pat->sourceId != 0) + int(!pat->sources.empty()) +
            int(pat->allBodies) >
        1)
      throw std::runtime_error(
          "Pattern: give one of source_id, sources or all_bodies");
    if (j.contains("sources") && pat->sources.empty())
      throw std::runtime_error(
          "Pattern: `sources` is empty; list the features whose bodies to "
          "mirror, or pass all_bodies: true");
    if (pat->kind == PatternKind::Mirror) {
      pat->planeId = IdField(j, "parent_id", false);
      if (j.contains("base_plane"))
        pat->basePlane =
            PlaneTypeFromString(j.at("base_plane").get<std::string>());
    } else {
      pat->axis = AxisRefFromJson(j.at("axis"));
      ReadExpr(j, "count", pat->count);
      if (pat->kind == PatternKind::Linear) {
        pat->spacing = j.value("spacing", 5.0);
        pat->spacing.expr = ReadExprText(j, "spacing");
      } else {
        pat->angleDeg = j.value("angle_deg", 90.0);
        pat->angleDeg.expr = ReadExprText(j, "angle");
      }
    }
    out = std::move(pat);
  }

  if (!out) {
    // Reached only when kFeatureTypes lists a type the chain above does not
    // build — the row-without-a-branch half of the drift the gate catches.
    throw std::runtime_error(
        "Feature type '" + type +
        "' is listed in kFeatureTypes but FeatureFromJson has no branch for "
        "it — add the branch, or drop the row.");
  }
  out->SetId(
      j.value("id", uint64_t{0})); // v1 files have no id; Document assigns
  out->SetMaterial(
      j.value("material", std::string{})); // absent (pre-v10) = default
  if (j.contains("mass_override"))         // absent (pre-v240) = the material's
    out->SetMassOverride(
        MassOverrideFromJson(j.at("mass_override"), "mass_override"));
  if (j.contains("appearance")) { // absent (pre-v54) = pure material
    readctx::RefuseUnknownKeys(j.at("appearance"),
                               {"color", "roughness", "metallic", "anisotropy",
                                "brush", "brush_axis", "clearcoat",
                                "clearcoat_roughness", "painted"},
                               "appearance");
    out->SetAppearance(AppearanceFromJson(j.at("appearance")));
  }
  if (j.contains("face_appearance")) { // absent (pre-v164) = none
    std::vector<FaceAppearance> faces;
    for (const json& a : j.at("face_appearance")) {
      readctx::RefuseUnknownKeys(
          a,
          {"element", "color", "roughness", "metallic", "anisotropy", "brush",
           "brush_axis", "clearcoat", "clearcoat_roughness", "painted"},
          "face_appearance");
      FaceAppearance fa{a.at("element").get<std::string>(),
                        AppearanceFromJson(a)};
      // An entry that sets nothing would be an override that is not one;
      // refused rather than carried, as set_appearance never writes one.
      if (fa.element.empty() || !fa.look.Any())
        throw std::runtime_error(
            std::string("face_appearance entry needs an `element` and at "
                        "least one of ") +
            kLookKeys);
      faces.push_back(std::move(fa));
    }
    out->SetFaceAppearances(std::move(faces));
  }
  out->SetSuppressed(j.value("suppressed", false)); // absent (pre-v19) = active
  return out;
}

} // namespace DocumentIO
