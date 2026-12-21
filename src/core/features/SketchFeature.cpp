// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/SketchFeature.h"

#include "core/DatumFrame.h"
#include "core/ElementHistory.h"
#include "core/ModelSpace.h"
#include "core/features/DerivedFeature.h"
#include "core/sketch/SketchSection.h"

#include "common/Logger.h"
#include "core/Angles.h"
#include "core/Units.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/FrameFeature.h"
#include "core/sketch/ExternalPrint.h"
#include "core/sketch/SketchFillet.h"
#include "core/sketch/SketchOrientation.h"
#include "core/sketch/SketchProfile.h" // SegmentIntersect
#include "core/sketch/SketchSolver.h"
#include "core/sketch/SketchSpline.h"
#include "core/sketch/SketchSplit.h"
#include "core/sketch/SketchText.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <type_traits>
#include <variant>
#include <vector>

namespace {
// Angles (radians) where segment [la,lb] crosses the circle (center, r), for
// intersection params strictly inside the segment. 0, 1, or 2 values.
std::vector<double> LineCircleAngles(glm::dvec2 center, double r, glm::dvec2 la,
                                     glm::dvec2 lb) {
  std::vector<double> out;
  const glm::dvec2 d = lb - la, f = la - center;
  const double A = glm::dot(d, d);
  if (A < 1e-12)
    return out;
  const double B = 2.0 * glm::dot(f, d);
  const double C = glm::dot(f, f) - r * r;
  double disc = B * B - 4.0 * A * C;
  if (disc < 0.0)
    return out;
  disc = std::sqrt(disc);
  for (double t : {(-B - disc) / (2.0 * A), (-B + disc) / (2.0 * A)}) {
    if (t > 1e-4 && t < 1.0 - 1e-4) {
      glm::dvec2 p = la + t * d;
      out.push_back(std::atan2(p.y - center.y, p.x - center.x));
    }
  }
  return out;
}

// Params t in (0,1) along segment [a, a+d] where it crosses circle (center, r).
std::vector<double> LineCircleParams(glm::dvec2 a, glm::dvec2 d,
                                     glm::dvec2 center, double r) {
  std::vector<double> out;
  const double A = glm::dot(d, d);
  if (A < 1e-12)
    return out;
  const glm::dvec2 f = a - center;
  const double B = 2.0 * glm::dot(f, d);
  const double C = glm::dot(f, f) - r * r;
  double disc = B * B - 4.0 * A * C;
  if (disc < 0.0)
    return out;
  disc = std::sqrt(disc);
  for (double t : {(-B - disc) / (2.0 * A), (-B + disc) / (2.0 * A)})
    if (t > 1e-4 && t < 1.0 - 1e-4)
      out.push_back(t);
  return out;
}

// Angles (radians) on circle (c1, r1) where circle (c2, r2) crosses it.
// Tangent/concentric/separate pairs yield none.
std::vector<double> CircleCircleAngles(glm::dvec2 c1, double r1, glm::dvec2 c2,
                                       double r2) {
  std::vector<double> out;
  const glm::dvec2 d(double(c2.x) - c1.x, double(c2.y) - c1.y);
  const double dist = std::hypot(d.x, d.y);
  if (dist < 1e-9 || dist > r1 + r2 - 1e-9 || dist < std::abs(r1 - r2) + 1e-9) {
    return out;
  }
  const double a = (r1 * r1 - r2 * r2 + dist * dist) / (2.0 * dist);
  const double h2 = r1 * r1 - a * a;
  if (h2 <= 0.0)
    return out;
  const double h = std::sqrt(h2);
  const glm::dvec2 u = d / dist;
  const glm::dvec2 mid(c1.x + u.x * a, c1.y + u.y * a);
  const glm::dvec2 perp(-u.y, u.x);
  for (const double sign : {1.0, -1.0}) {
    const glm::dvec2 p(mid.x + perp.x * h * sign, mid.y + perp.y * h * sign);
    out.push_back(std::atan2(p.y - c1.y, p.x - c1.x));
  }
  return out;
}

// True if angle `ang` lies within an arc's CCW sweep [startAngle, endAngle].
bool AngleInArc(double ang, const sketch::Arc& arc) {
  double s = arc.startAngle, en = arc.endAngle;
  while (en <= s)
    en += 2.0 * M_PI;
  while (ang < s)
    ang += 2.0 * M_PI;
  while (ang >= s + 2.0 * M_PI)
    ang -= 2.0 * M_PI;
  return ang <= en + 1e-6;
}
} // namespace

namespace sketch {

std::optional<std::pair<size_t, bool>> PoleField(const std::string& field) {
  // "p<k>x" / "p<k>y": pole k's coordinate.
  if (field.size() < 3 || field[0] != 'p' ||
      (field.back() != 'x' && field.back() != 'y'))
    return std::nullopt;
  size_t k = 0;
  for (size_t i = 1; i + 1 < field.size(); i++) {
    if (field[i] < '0' || field[i] > '9')
      return std::nullopt;
    k = k * 10 + static_cast<size_t>(field[i] - '0');
  }
  return std::pair<size_t, bool>{k, field.back() == 'x'};
}

std::vector<std::string> EntityExprFields(const Entity& e) {
  return std::visit(
      [](const auto& g) -> std::vector<std::string> {
        using T = std::decay_t<decltype(g)>;
        if constexpr (std::is_same_v<T, Point>)
          return {"x", "y"};
        else if constexpr (std::is_same_v<T, Line>)
          return {"ax", "ay", "bx", "by"};
        else if constexpr (std::is_same_v<T, Circle>)
          return {"cx", "cy", "r"};
        else if constexpr (std::is_same_v<T, Arc>)
          return {"cx", "cy", "r", "start_angle_deg", "end_angle_deg"};
        else if constexpr (std::is_same_v<T, BSpline>) {
          // Every pole, so an outline drawn as a spline (a knight's head, a
          // cam lobe) can follow a variable the way a polyline does.
          std::vector<std::string> out;
          for (size_t k = 0; k < g.poles.size(); k++) {
            out.push_back("p" + std::to_string(k) + "x");
            out.push_back("p" + std::to_string(k) + "y");
          }
          return out;
        } else if constexpr (std::is_same_v<T, Text>)
          return {"x", "y", "height", "angle_deg", "spacing"};
        else // Ellipse: no expr-driven scalar fields in v1
          return {};
      },
      e);
}

std::optional<double> GetEntityField(const Entity& e,
                                     const std::string& field) {
  return std::visit(
      [&](const auto& g) -> std::optional<double> {
        using T = std::decay_t<decltype(g)>;
        if constexpr (std::is_same_v<T, Point>) {
          if (field == "x")
            return g.p.x;
          if (field == "y")
            return g.p.y;
        } else if constexpr (std::is_same_v<T, Line>) {
          if (field == "ax")
            return g.a.x;
          if (field == "ay")
            return g.a.y;
          if (field == "bx")
            return g.b.x;
          if (field == "by")
            return g.b.y;
        } else if constexpr (std::is_same_v<T, Circle> ||
                             std::is_same_v<T, Arc>) {
          if (field == "cx")
            return g.center.x;
          if (field == "cy")
            return g.center.y;
          if (field == "r")
            return g.radius;
          if constexpr (std::is_same_v<T, Arc>) {
            // Stored in radians; the expression speaks degrees.
            if (field == "start_angle_deg")
              return angles::ToDegrees(g.startAngle);
            if (field == "end_angle_deg")
              return angles::ToDegrees(g.endAngle);
          }
        } else if constexpr (std::is_same_v<T, BSpline>) {
          if (const auto pf = PoleField(field);
              pf && pf->first < g.poles.size())
            return pf->second ? g.poles[pf->first].x : g.poles[pf->first].y;
        } else if constexpr (std::is_same_v<T, Text>) {
          if (field == "x")
            return g.anchor.x;
          if (field == "y")
            return g.anchor.y;
          if (field == "height")
            return g.height;
          if (field == "angle_deg") // the expression speaks degrees
            return angles::ToDegrees(g.angle);
          if (field == "spacing")
            return g.spacing;
        }
        return std::nullopt;
      },
      e);
}

bool SetEntityField(Entity& e, const std::string& field, double value) {
  const double f = value;
  return std::visit(
      [&](auto& g) -> bool {
        using T = std::decay_t<decltype(g)>;
        if constexpr (std::is_same_v<T, Point>) {
          if (field == "x") {
            g.p.x = f;
            return true;
          }
          if (field == "y") {
            g.p.y = f;
            return true;
          }
        } else if constexpr (std::is_same_v<T, Line>) {
          if (field == "ax") {
            g.a.x = f;
            return true;
          }
          if (field == "ay") {
            g.a.y = f;
            return true;
          }
          if (field == "bx") {
            g.b.x = f;
            return true;
          }
          if (field == "by") {
            g.b.y = f;
            return true;
          }
        } else if constexpr (std::is_same_v<T, Circle> ||
                             std::is_same_v<T, Arc>) {
          if (field == "cx") {
            g.center.x = f;
            return true;
          }
          if (field == "cy") {
            g.center.y = f;
            return true;
          }
          if (field == "r") {
            g.radius = value;
            return true;
          }
          if constexpr (std::is_same_v<T, Arc>) {
            if (field == "start_angle_deg") {
              g.startAngle = angles::ToRadians(value);
              return true;
            }
            if (field == "end_angle_deg") {
              g.endAngle = angles::ToRadians(value);
              return true;
            }
          }
        } else if constexpr (std::is_same_v<T, BSpline>) {
          if (const auto pf = PoleField(field);
              pf && pf->first < g.poles.size()) {
            (pf->second ? g.poles[pf->first].x : g.poles[pf->first].y) = f;
            return true;
          }
        } else if constexpr (std::is_same_v<T, Text>) {
          if (field == "x") {
            g.anchor.x = f;
            return true;
          }
          if (field == "y") {
            g.anchor.y = f;
            return true;
          }
          if (field == "height") {
            g.height = value;
            return true;
          }
          if (field == "angle_deg") {
            g.angle = angles::ToRadians(value);
            return true;
          }
          if (field == "spacing") {
            g.spacing = value;
            return true;
          }
        }
        return false;
      },
      e);
}

} // namespace sketch

SketchFeature::SketchFeature(const std::string& name, const SketchPlane& p)
    : plane(p) {
  m_name = name;
}

namespace {

// FNV-1a over the bytes that make an entity what it is.
struct Fnv {
  uint64_t h = 1469598103934665603ull;
  void Bytes(const void* p, size_t n) {
    const auto* b = static_cast<const unsigned char*>(p);
    for (size_t i = 0; i < n; i++) {
      h ^= b[i];
      h *= 1099511628211ull;
    }
  }
  void Num(double v) {
    if (v == 0.0)
      v = 0.0; // -0.0 and 0.0 are one coordinate
    Bytes(&v, sizeof v);
  }
  void Vec(const glm::dvec2& v) {
    Num(v.x);
    Num(v.y);
  }
  void Text(const std::string& s) {
    const uint64_t n = s.size();
    Bytes(&n, sizeof n);
    Bytes(s.data(), s.size());
  }
};

uint64_t SplitMix(uint64_t x) {
  x += 0x9E3779B97F4A7C15ull;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
  return x ^ (x >> 31);
}

uint64_t ContentHash(const sketch::Entity& e) {
  Fnv f;
  const uint64_t kind = e.index();
  f.Bytes(&kind, sizeof kind);
  std::visit(
      [&f](const auto& x) {
        using T = std::decay_t<decltype(x)>;
        const bool construction = x.construction;
        f.Bytes(&construction, sizeof construction);
        if constexpr (std::is_same_v<T, sketch::Point>) {
          f.Vec(x.p);
        } else if constexpr (std::is_same_v<T, sketch::Line>) {
          f.Vec(x.a);
          f.Vec(x.b);
        } else if constexpr (std::is_same_v<T, sketch::Circle>) {
          f.Vec(x.center);
          f.Num(x.radius);
        } else if constexpr (std::is_same_v<T, sketch::Arc>) {
          f.Vec(x.center);
          f.Num(x.radius);
          f.Num(x.startAngle);
          f.Num(x.endAngle);
        } else if constexpr (std::is_same_v<T, sketch::Ellipse>) {
          f.Vec(x.center);
          f.Num(x.rMajor);
          f.Num(x.rMinor);
          f.Num(x.rotation);
        } else if constexpr (std::is_same_v<T, sketch::EllipseArc>) {
          f.Vec(x.center);
          f.Num(x.rMajor);
          f.Num(x.rMinor);
          f.Num(x.rotation);
          f.Num(x.startParam);
          f.Num(x.endParam);
        } else if constexpr (std::is_same_v<T, sketch::BSpline>) {
          for (const glm::dvec2& pole : x.poles)
            f.Vec(pole);
          // Stored knots are the curve too (an empty vector hashes as it
          // always did).
          for (double k : x.knots)
            f.Num(k);
        } else if constexpr (std::is_same_v<T, sketch::Text>) {
          f.Vec(x.anchor);
          f.Text(x.text);
          f.Text(x.font);
          f.Num(x.height);
          f.Num(x.angle);
          f.Num(x.spacing);
        }
      },
      e);
  return f.h;
}

} // namespace

uint32_t SketchFeature::MintEntityId(const sketch::Entity& e) const {
  // 0 is "none", and ids from kDatumBase up are the origin and axes: a real
  // entity minted there would be read as a datum.
  const uint64_t h = ContentHash(e);
  for (uint64_t attempt = 0;; attempt++) {
    const uint32_t id = static_cast<uint32_t>(
        1 + SplitMix(h + attempt) % (uint64_t{sketch::kDatumBase} - 1));
    const bool taken = std::any_of(
        entities.begin(), entities.end(),
        [id](const sketch::Entity& x) { return sketch::EntityId(x) == id; });
    if (!taken)
      return id;
  }
}

uint32_t SketchFeature::AddEntity(sketch::Entity e) {
  const uint32_t id = MintEntityId(e);
  sketch::SetEntityId(e, id);
  entities.push_back(std::move(e));
  return id;
}

size_t SketchFeature::IndexOfEntity(uint32_t id) const {
  if (id == 0)
    return std::numeric_limits<size_t>::max();
  for (size_t i = 0; i < entities.size(); i++)
    if (sketch::EntityId(entities[i]) == id)
      return i;
  return std::numeric_limits<size_t>::max();
}

std::vector<std::vector<uint32_t>>
SketchFeature::SiblingRegions(const std::vector<uint32_t>& ids) const {
  const std::set<uint32_t> idSet(ids.begin(), ids.end());
  for (const sketch::DerivedOp& op : derived) {
    // A linked copy is a loose paste, not a replication of one shape — its
    // copy being a separate profile IS a reasonable intent. Patterns and
    // mirrors replicate; those expand.
    if (op.kind == sketch::DerivedKind::LinkedCopy)
      continue;
    // Family member id-sets: the sources, then each replication index k
    // (a multi-entity source contributes one Inst per entity per k).
    std::vector<std::set<uint32_t>> members;
    members.emplace_back(op.sourceIds.begin(), op.sourceIds.end());
    std::map<int, std::set<uint32_t>> byK;
    for (const sketch::DerivedOp::Inst& in : op.instances)
      byK[in.k].insert(in.genId);
    for (auto& [k, s] : byK)
      members.push_back(std::move(s));
    const bool isMember =
        std::any_of(members.begin(), members.end(),
                    [&](const std::set<uint32_t>& m) { return m == idSet; });
    if (!isMember)
      continue;
    // Every member that forms a whole profile loop right now, in
    // LoopEntityIds order so each row is a valid `regions` entry.
    std::vector<std::vector<uint32_t>> regions;
    for (const sketch::Loop& loop : sketch::BuildLoops(entities)) {
      std::vector<uint32_t> lids = sketch::LoopEntityIds(loop);
      const std::set<uint32_t> lset(lids.begin(), lids.end());
      if (std::any_of(members.begin(), members.end(),
                      [&](const std::set<uint32_t>& m) { return m == lset; }))
        regions.push_back(std::move(lids));
    }
    if (!regions.empty())
      return regions;
  }
  return {ids};
}

uint32_t SketchFeature::AddImage(sketch::ReferenceImage img) {
  const uint32_t id = nextImageId++;
  img.id = id;
  if (img.asset.empty())
    img.asset = std::to_string(GetId()) + "-" + std::to_string(id) + ".png";
  images.push_back(std::move(img));
  return id;
}

size_t SketchFeature::IndexOfImage(uint32_t id) const {
  if (id == 0)
    return std::numeric_limits<size_t>::max();
  for (size_t i = 0; i < images.size(); i++)
    if (images[i].id == id)
      return i;
  return std::numeric_limits<size_t>::max();
}

bool SketchFeature::DeleteImage(uint32_t id) {
  const size_t idx = IndexOfImage(id);
  if (idx == std::numeric_limits<size_t>::max())
    return false;
  images.erase(images.begin() + idx);
  return true;
}

bool SketchFeature::CalibrateImage(uint32_t id, glm::dvec2 p1, glm::dvec2 p2,
                                   double distance, int alignAxis) {
  const size_t idx = IndexOfImage(id);
  if (idx == std::numeric_limits<size_t>::max())
    return false;
  sketch::ReferenceImage& img = images[idx];
  const glm::dvec2 d(double(p2.x) - p1.x, double(p2.y) - p1.y);
  const double curLen = std::hypot(d.x, d.y);
  if (curLen < 1e-9 || distance <= 0.0)
    return false; // coincident picks or a non-positive target: nothing to do

  // Recover p1's pixel coordinate under the CURRENT placement so we can hold it
  // fixed while the scale (and maybe rotation) changes:
  //   pix = R(-rotation) * (p - origin) / unitsPerPixel.
  const double c = std::cos(img.rotation), s = std::sin(img.rotation);
  const glm::dvec2 rel(double(p1.x) - img.origin.x,
                       double(p1.y) - img.origin.y);
  const double invScale =
      img.unitsPerPixel != 0.0 ? 1.0 / img.unitsPerPixel : 0.0;
  const glm::dvec2 pix1((c * rel.x + s * rel.y) * invScale,
                        (-s * rel.x + c * rel.y) * invScale);

  // New rotation: align the p1->p2 direction onto the chosen axis, else keep
  // it.
  double rot = img.rotation;
  if (alignAxis == 0 || alignAxis == 1) {
    const double target = alignAxis == 0 ? 0.0 : M_PI / 2.0;
    rot += target - std::atan2(d.y, d.x);
  }
  const double scale = img.unitsPerPixel * (distance / curLen);

  // Re-anchor the origin so p1's pixel maps back to p1 under the new transform.
  const double c2 = std::cos(rot), s2 = std::sin(rot);
  const glm::dvec2 offset(scale * (c2 * pix1.x - s2 * pix1.y),
                          scale * (s2 * pix1.x + c2 * pix1.y));
  img.origin = glm::dvec2(double(double(p1.x) - offset.x),
                          double(double(p1.y) - offset.y));
  img.rotation = rot;
  img.unitsPerPixel = scale;
  return true;
}

std::array<uint32_t, 4> SketchFeature::AddRectangle(glm::dvec2 c1,
                                                    glm::dvec2 c2) {
  using K = sketch::ConstraintKind;
  const glm::dvec2 a{c1.x, c1.y}, b{c2.x, c1.y}, c{c2.x, c2.y}, d{c1.x, c2.y};
  const uint32_t l0 = AddEntity(sketch::Line{a, b}); // bottom (horizontal)
  const uint32_t l1 = AddEntity(sketch::Line{b, c}); // right (vertical)
  const uint32_t l2 = AddEntity(sketch::Line{c, d}); // top (horizontal)
  const uint32_t l3 = AddEntity(sketch::Line{d, a}); // left (vertical)
  // Corner coincidents: end of each line meets the start of the next.
  constraints.push_back({K::Coincident, {l0, 1}, {l1, 0}, 0.0});
  constraints.push_back({K::Coincident, {l1, 1}, {l2, 0}, 0.0});
  constraints.push_back({K::Coincident, {l2, 1}, {l3, 0}, 0.0});
  constraints.push_back({K::Coincident, {l3, 1}, {l0, 0}, 0.0});
  // Axis alignment on the whole sides.
  constraints.push_back({K::Horizontal, {l0, 0}, {0, 0}, 0.0});
  constraints.push_back({K::Horizontal, {l2, 0}, {0, 0}, 0.0});
  constraints.push_back({K::Vertical, {l1, 0}, {0, 0}, 0.0});
  constraints.push_back({K::Vertical, {l3, 0}, {0, 0}, 0.0});
  return {l0, l1, l2, l3};
}

std::array<uint32_t, 5> SketchFeature::AddRectangleCentered(glm::dvec2 center,
                                                            glm::dvec2 corner) {
  using K = sketch::ConstraintKind;
  const auto ids = AddRectangle(2.0 * center - corner, corner);
  // Anchor: a centre point held midway between the diagonal corners —
  // Symmetric about a POINT (the solver's P2PSymmetric point overload), so
  // the rectangle stays centred on it when dimensioned or dragged.
  const uint32_t p = AddEntity(sketch::Point{center});
  sketch::Constraint sym{K::Symmetric, {ids[0], 0}, {ids[2], 0}};
  sym.c = {p, 0};
  constraints.push_back(sym);
  return {ids[0], ids[1], ids[2], ids[3], p};
}

namespace {
// Does constraint kind `k` read its second ref (`b`)? Horizontal/Vertical/
// Radius are whole-entity on `a` only; the rest use both.
bool UsesSecondRef(sketch::ConstraintKind k) {
  using K = sketch::ConstraintKind;
  return k != K::Horizontal && k != K::Vertical && k != K::Radius &&
         k != K::Diameter && k != K::ArcLength;
}
// Coincident/Horizontal/Vertical are "trivial" — losing them to a delete isn't
// worth warning the user about (matches SolveSpace's
// PruneRequestsAndConstraints).
bool IsTrivial(sketch::ConstraintKind k) {
  using K = sketch::ConstraintKind;
  return k == K::Coincident || k == K::Horizontal || k == K::Vertical;
}

// The refusal of an edit to an entity a linked op or the model generates.
std::string GeneratedRefusal(uint32_t id, const std::string& by,
                             const char* verb) {
  return "entity " + std::to_string(id) + " is generated by " + by + "; " +
         verb +
         " its source, or delete the operation to free the copies (an edit "
         "here is re-stamped at the next regeneration)";
}

// Which refs of a constraint name a POINT (rather than a whole curve, which a
// line's {id, 0} also spells). `cIsLine`: the third ref names a line, which
// makes a symmetric one about that line.
struct PointSlots {
  bool a = false, b = false, c = false;
};
PointSlots PointSlotsOf(const sketch::Constraint& con, bool cIsLine) {
  using K = sketch::ConstraintKind;
  switch (con.kind) {
  case K::Coincident:
  case K::Distance:
  case K::DistanceX:
  case K::DistanceY:
  case K::SplineJoint: // the two meeting ends
    return {true, true, false};
  case K::Horizontal:
  case K::Vertical: // two points, or one line with no second ref
    return con.b.entity != 0 ? PointSlots{true, true, false} : PointSlots{};
  case K::PointOnLine:
  case K::Midpoint:
  case K::DistancePL:
  case K::Fixed:
    return {true, false, false};
  case K::Symmetric: // about a line, or about a point
    return {true, true, !cIsLine};
  default:
    return {};
  }
}
} // namespace

size_t SketchFeature::DeleteEntity(uint32_t id) {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return 0;

  using K = sketch::ConstraintKind;
  auto onDeleted = [&](const sketch::PointRef& r) { return r.entity == id; };

  // 1. Per point of the dying entity (keyed by `which`), collect the surviving
  //    points directly coincident with it, so the chain A~B~C survives as A~C
  //    once B is gone (transitive coincidence repair).
  std::map<uint8_t, std::vector<sketch::PointRef>> survivors;
  for (const auto& c : constraints) {
    if (c.kind != K::Coincident)
      continue;
    const bool aDel = onDeleted(c.a), bDel = onDeleted(c.b);
    if (aDel && !bDel)
      survivors[c.a.which].push_back(c.b);
    else if (bDel && !aDel)
      survivors[c.b.which].push_back(c.a);
  }

  // 2. Drop every constraint that references the dying entity (only via the
  //    refs its kind actually reads); count non-trivial losses for a warning.
  size_t droppedNonTrivial = 0;
  std::vector<sketch::Constraint> kept;
  kept.reserve(constraints.size());
  for (const auto& c : constraints) {
    const bool hit =
        c.a.entity == id || (UsesSecondRef(c.kind) && c.b.entity == id) ||
        (c.kind == K::Symmetric && c.c.entity == id); // the symmetry line/point
    if (hit) {
      if (!IsTrivial(c.kind))
        droppedNonTrivial++;
      continue;
    }
    kept.push_back(c);
  }

  // 3. Re-link the salvaged survivors pairwise.
  for (auto& [which, pts] : survivors) {
    (void)which;
    for (size_t i = 1; i < pts.size(); i++)
      kept.push_back({K::Coincident, pts[i - 1], pts[i], 0.0});
  }

  constraints = std::move(kept);
  entities.erase(entities.begin() + idx);
  entityExprs.erase(id); // any coordinate expressions die with the entity
  std::erase_if(traced,
                [&](const sketch::TracedFrom& t) { return t.entity == id; });
  // A piece cut from it now counts as cut from what it was cut from.
  const auto origin = splitFrom.find(id);
  const uint32_t up = origin == splitFrom.end() ? 0 : origin->second;
  splitFrom.erase(id);
  for (auto it = splitFrom.begin(); it != splitFrom.end();) {
    if (it->second == id && up == 0) {
      it = splitFrom.erase(it);
      continue;
    }
    if (it->second == id)
      it->second = up;
    ++it;
  }
  return droppedNonTrivial;
}

uint32_t SketchFeature::SplitOrigin(uint32_t id) const {
  std::set<uint32_t> seen{id};
  for (auto it = splitFrom.find(id); it != splitFrom.end();
       it = splitFrom.find(it->second)) {
    if (!seen.insert(it->second).second)
      return 0; // a loop is damage: no origin
    if (IndexOfEntity(it->second) != std::numeric_limits<size_t>::max())
      return it->second;
  }
  return 0;
}

std::vector<uint32_t> SketchFeature::SplitPiecesOf(uint32_t id) const {
  std::vector<uint32_t> out;
  if (splitFrom.empty())
    return out;
  for (const auto& e : entities) {
    const uint32_t piece = sketch::EntityId(e);
    std::set<uint32_t> seen{piece};
    for (uint32_t at = SplitOrigin(piece); at != 0 && seen.insert(at).second;
         at = SplitOrigin(at))
      if (at == id) {
        out.push_back(piece);
        break;
      }
  }
  std::sort(out.begin(), out.end());
  return out;
}

uint32_t SketchFeature::SplitLineForTrim(uint32_t id, glm::dvec2 P) {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return 0;
  auto* line = std::get_if<sketch::Line>(&entities[idx]);
  if (!line)
    return 0;
  const glm::dvec2 a = line->a, b = line->b;
  const double eps = 1e-4;
  if (glm::length(P - a) < eps || glm::length(P - b) < eps)
    return 0; // degenerate: split at an endpoint

  using K = sketch::ConstraintKind;
  line->b = P; // piece 1: a -> P (keeps id)
  const uint32_t newId = AddEntity(sketch::Line{P, b}); // piece 2: P -> b
  splitFrom[newId] = id;

  // Move every reference to the original far endpoint (id, 1) onto piece 2.
  // This carries endpoint coincidents/point-on-line and, for a whole-edge
  // distance {id,0}-{id,1}, re-anchors it to span {id,0}-{newId,1}.
  for (auto& c : constraints) {
    if (c.a.entity == id && c.a.which == 1)
      c.a = {newId, 1};
    if (c.b.entity == id && c.b.which == 1)
      c.b = {newId, 1};
  }
  // Copy axis/parallel constraints onto piece 2 so it stays aligned like the
  // piece that kept the id (H/V keep a trimmed rectangle side straight).
  std::vector<sketch::Constraint> copies;
  for (const auto& c : constraints) {
    if (c.kind != K::Horizontal && c.kind != K::Vertical &&
        c.kind != K::Parallel && c.kind != K::Perpendicular)
      continue;
    sketch::Constraint copy = c;
    bool refs = false;
    if (copy.a.entity == id) {
      copy.a.entity = newId;
      refs = true;
    }
    if (UsesSecondRef(copy.kind) && copy.b.entity == id) {
      copy.b.entity = newId;
      refs = true;
    }
    if (refs)
      copies.push_back(copy);
  }
  for (const auto& c : copies)
    constraints.push_back(c);
  // Join the two pieces at the cut.
  constraints.push_back({K::Coincident, {id, 1}, {newId, 0}, 0.0});
  return newId;
}

namespace {
// What a split names a curve in its refusals: "line 5".
std::string CurveName(const sketch::Entity& e) {
  const std::string id = std::to_string(sketch::EntityId(e));
  if (std::holds_alternative<sketch::Line>(e))
    return "line " + id;
  if (std::holds_alternative<sketch::Arc>(e))
    return "arc " + id;
  if (std::holds_alternative<sketch::Circle>(e))
    return "circle " + id;
  if (std::holds_alternative<sketch::Ellipse>(e))
    return "ellipse " + id;
  if (std::holds_alternative<sketch::EllipseArc>(e))
    return "elliptical arc " + id;
  if (std::holds_alternative<sketch::BSpline>(e))
    return "spline " + id;
  return "entity " + id;
}
std::string Coord(glm::dvec2 p) {
  return "(" + units::FormatNumber(p.x) + ", " + units::FormatNumber(p.y) + ")";
}
// A joint this close to another curve's end (or a point) is made coincident
// with it, mm.
constexpr double kJointOnEnd = 1e-6;
// Where a split's joint (at `at`) is held: coincident with another curve's
// end (or a point) there, replacing the point-on-curve that held that end
// on the split curve; else on the crossing curve; else it slides. `pieces`
// are the split's own pieces, which are not "another curve".
void HoldJoint(SketchFeature& sk, const sketch::PointRef& joint, glm::dvec2 at,
               uint32_t crossing, const std::vector<uint32_t>& pieces,
               std::vector<sketch::Constraint>& added) {
  using K = sketch::ConstraintKind;
  std::optional<sketch::PointRef> end;
  for (const sketch::Entity& e : sk.entities) {
    const uint32_t eid = sketch::EntityId(e);
    if (std::find(pieces.begin(), pieces.end(), eid) != pieces.end())
      continue;
    std::vector<uint8_t> ws = sketch::EndsOf(e);
    if (std::holds_alternative<sketch::Point>(e))
      ws = {0};
    for (uint8_t w : ws)
      if (glm::length(sketch::EntityPointUV(e, w) - at) < kJointOnEnd) {
        end = sketch::PointRef{eid, w};
        break;
      }
    if (end)
      break;
  }
  if (end) {
    const sketch::Constraint join{K::Coincident, joint, *end, 0.0};
    const std::vector<size_t> gone = sketch::SubsumedBy(sk, join);
    for (auto it = gone.rbegin(); it != gone.rend(); ++it)
      sk.constraints.erase(sk.constraints.begin() +
                           static_cast<std::ptrdiff_t>(*it));
    added.push_back(join);
  } else if (crossing != 0) {
    added.push_back({K::PointOnLine, joint, {crossing, 0}, 0.0});
  }
}

// The `count` axis ends (which 3..6) of an ellipse farthest, in its
// parameter, from both of the parameters t1 and t2.
std::vector<uint8_t> FarAxisEnds(double t1, double t2, size_t count) {
  const std::pair<uint8_t, double> ends[] = {
      {sketch::kEllipseMajorPos, 0.0},
      {sketch::kEllipseMinorPos, 0.5 * M_PI},
      {sketch::kEllipseMajorNeg, M_PI},
      {sketch::kEllipseMinorNeg, 1.5 * M_PI}};
  const auto apart = [](double a, double b) {
    const double d = std::fmod(std::abs(a - b), 2.0 * M_PI);
    return std::min(d, 2.0 * M_PI - d);
  };
  std::vector<std::pair<double, uint8_t>> byDistance;
  for (const auto& [w, t] : ends)
    byDistance.push_back({-std::min(apart(t, t1), apart(t, t2)), w});
  std::stable_sort(
      byDistance.begin(), byDistance.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<uint8_t> out;
  for (size_t i = 0; i < count && i < byDistance.size(); i++)
    out.push_back(byDistance[i].second);
  return out;
}
} // namespace

std::string SketchFeature::SplitRefusal(uint32_t id) const {
  using K = sketch::ConstraintKind;
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return "no sketch entity with id " + std::to_string(id);
  const sketch::Entity& e = entities[idx];
  const char* accepted = "Split takes lines, arcs, circles, ellipses, "
                         "elliptical arcs and splines";
  if (const auto* bs = std::get_if<sketch::BSpline>(&e);
      bs && !sketch::Splittable(e))
    return "spline " + std::to_string(id) + " has " +
           std::to_string(bs->poles.size()) +
           " pole(s), which is no curve to split (" + accepted + ")";
  if (!sketch::Splittable(e))
    return "entity " + std::to_string(id) + " is " +
           (std::holds_alternative<sketch::Point>(e) ? "a point" : "a label") +
           ", which has no curve to split (" + accepted + ")";
  const auto rigid = [](double a, double b) {
    return !(b > 0.0) || !(a > b * (1.0 + 1e-9));
  };
  if ((std::holds_alternative<sketch::Ellipse>(e) &&
       rigid(std::get<sketch::Ellipse>(e).rMajor,
             std::get<sketch::Ellipse>(e).rMinor)) ||
      (std::holds_alternative<sketch::EllipseArc>(e) &&
       rigid(std::get<sketch::EllipseArc>(e).rMajor,
             std::get<sketch::EllipseArc>(e).rMinor)))
    return CurveName(e) +
           " is circle-shaped (its radii are equal), which the solver holds "
           "rigid, so its pieces could not follow each other: draw it as a "
           "circle or an arc to split it";
  if (std::string by = GeneratedBy(id); !by.empty())
    return GeneratedRefusal(id, by, "split");
  const bool line = std::holds_alternative<sketch::Line>(e);
  for (size_t k = 0; k < constraints.size(); k++) {
    const sketch::Constraint& c = constraints[k];
    if (line && c.kind == K::Equal && (c.a.entity == id || c.b.entity == id))
      return CurveName(e) + " carries an equal length (constraint " +
             std::to_string(k) +
             "), which two pieces cannot keep: delete it, then split";
    if (c.kind == K::ArcLength && c.a.entity == id)
      return CurveName(e) + " carries an arc length (constraint " +
             std::to_string(k) +
             "), which two pieces cannot keep: delete it, then split";
  }
  return {};
}

std::vector<uint32_t>
SketchFeature::SplitEntity(uint32_t id, const std::vector<SplitCut>& cuts,
                           std::string* whyNot, CutReport* report) {
  const auto fail = [&](const std::string& why) -> std::vector<uint32_t> {
    if (whyNot)
      *whyNot = why;
    return {};
  };
  if (std::string why = SplitRefusal(id); !why.empty())
    return fail(why);
  const sketch::Entity curve = entities[IndexOfEntity(id)];
  const std::string name = CurveName(curve);
  const size_t want = sketch::CutsFor(curve);
  const auto* spline = std::get_if<sketch::BSpline>(&curve);
  if (cuts.size() != want)
    return fail(name + " takes " + (want == 2 ? "two cuts" : "one cut") +
                (spline && sketch::SplineClosed(*spline)
                     ? " (a closed spline's seam is its other)"
                     : " (a closed curve is cut twice)") +
                ", got " + std::to_string(cuts.size()));
  const double length = sketch::CurveLength(curve);
  std::vector<glm::dvec2> at;
  std::vector<uint32_t> crossing;
  for (const SplitCut& cut : cuts) {
    if (!std::isfinite(cut.at.x) || !std::isfinite(cut.at.y))
      return fail("a cut is a point [u, v] in sketch mm");
    glm::dvec2 p{0.0};
    if (cut.crossing != 0) {
      sketch::Entity other;
      if (sketch::IsDatum(cut.crossing) && cut.crossing != sketch::kOrigin) {
        const auto [a, b] = sketch::DatumAxisEndpoints(cut.crossing);
        // The axis is a whole line: long enough to cross anything here.
        const double reach = 1e9;
        other = sketch::Line{a - reach * (b - a), a + reach * (b - a)};
      } else {
        const size_t oi = IndexOfEntity(cut.crossing);
        if (oi == std::numeric_limits<size_t>::max())
          return fail("crossing: no sketch entity with id " +
                      std::to_string(cut.crossing));
        if (cut.crossing == id)
          return fail("crossing: " + name + " cannot cross itself");
        other = entities[oi];
      }
      const std::vector<glm::dvec2> xs = sketch::Crossings(curve, other);
      if (xs.empty())
        return fail("entity " + std::to_string(cut.crossing) +
                    " does not cross " + name);
      p = xs[0];
      for (const glm::dvec2& x : xs)
        if (glm::length(x - cut.at) < glm::length(p - cut.at))
          p = x;
    } else {
      const auto nearest = sketch::NearestOnCurve(curve, cut.at);
      if (nearest->distance > 0.01 * length)
        return fail("the cut " + Coord(cut.at) + " is " +
                    units::FormatNumber(nearest->distance) + " mm from " +
                    name + ", more than a hundredth of its length (" +
                    units::FormatNumber(0.01 * length) + " mm)");
      p = nearest->at;
    }
    if (sketch::AtCurveEnd(curve, p))
      return fail("the cut " + Coord(p) + " is at " +
                  (spline && sketch::SplineClosed(*spline)
                       ? "the seam of " + name +
                             ", which is already its ends, so it splits "
                             "nothing"
                       : "an end of " + name + ", which splits nothing"));
    for (const glm::dvec2& q : at)
      if (glm::length(q - p) < 1e-4)
        return fail("the two cuts of " + name + " are at one point, " +
                    Coord(p));
    at.push_back(p);
    crossing.push_back(cut.crossing);
  }
  if (spline) {
    const double u = sketch::SplineParamNearest(*spline, at[0]);
    std::string why;
    const std::vector<uint32_t> ids =
        SplitSplineAt(id, u, at[0], crossing[0], 0, report, nullptr, &why);
    if (ids.empty())
      return fail(why);
    return ids;
  }
  return SplitAt(id, at, crossing, false);
}

std::vector<uint32_t>
SketchFeature::SplitAt(uint32_t id, const std::vector<glm::dvec2>& at,
                       const std::vector<uint32_t>& crossing, bool trim) {
  using K = sketch::ConstraintKind;
  const size_t idx = IndexOfEntity(id);
  const sketch::Entity original = entities[idx];
  std::vector<sketch::Entity> pieces = sketch::SplitPieces(original, at);
  if (pieces.size() != 2)
    return {};
  const bool line = std::holds_alternative<sketch::Line>(original);
  const bool circle = std::holds_alternative<sketch::Circle>(original);
  const bool ellipse = std::holds_alternative<sketch::Ellipse>(original);
  const bool ellArc = std::holds_alternative<sketch::EllipseArc>(original);
  const bool closed = circle || ellipse; // cut twice, no ends
  const uint8_t farEnd =
      line ? 1 : 2; // the end piece 2 takes (none on a closed curve)
  const auto isLineId = [&](uint32_t e) {
    if (sketch::IsDatum(e))
      return e != sketch::kOrigin;
    const size_t i = IndexOfEntity(e);
    return i != std::numeric_limits<size_t>::max() &&
           std::holds_alternative<sketch::Line>(entities[i]);
  };

  // Before anything moves: the tangents and curvatures joined at the far
  // end, read as the solver reads a joint (sketch::Solver: the first
  // coincident between an end of each).
  std::vector<bool> joinedFar(constraints.size(), false);
  if (!closed) {
    const std::vector<uint8_t> ends = sketch::EndsOf(original);
    for (size_t k = 0; k < constraints.size(); k++) {
      const sketch::Constraint& t = constraints[k];
      if ((t.kind != K::Tangent && t.kind != K::Curvature) ||
          (t.a.entity == id) == (t.b.entity == id))
        continue;
      const uint32_t other = t.a.entity == id ? t.b.entity : t.a.entity;
      const size_t oi = IndexOfEntity(other);
      if (oi == std::numeric_limits<size_t>::max())
        continue;
      const std::vector<uint8_t> otherEnds = sketch::EndsOf(entities[oi]);
      const auto isEnd = [](const std::vector<uint8_t>& es, uint8_t w) {
        return std::find(es.begin(), es.end(), w) != es.end();
      };
      for (const sketch::Constraint& c : constraints) {
        if (c.kind != K::Coincident)
          continue;
        bool found = false;
        for (const auto& [p, q] : {std::pair{c.a, c.b}, std::pair{c.b, c.a}})
          if (p.entity == id && isEnd(ends, p.which) && q.entity == other &&
              isEnd(otherEnds, q.which)) {
            joinedFar[k] = p.which == farEnd;
            found = true;
            break;
          }
        if (found)
          break;
      }
    }
  }

  entities[idx] = pieces[0];
  const uint32_t newId = AddEntity(pieces[1]); // may reallocate `entities`
  splitFrom[newId] = id;

  std::vector<sketch::Constraint> added;
  if (!closed) {
    // An end's constraints go with the piece that holds the end; so does a
    // tangent joined there. A whole-edge distance {id,0}-{id,1} therefore
    // spans both pieces.
    const auto move = [&](sketch::PointRef& r) {
      if (r.entity == id && r.which == farEnd)
        r = {newId, farEnd};
    };
    for (size_t k = 0; k < constraints.size(); k++) {
      sketch::Constraint& con = constraints[k];
      const PointSlots slots = PointSlotsOf(con, isLineId(con.c.entity));
      if (slots.a)
        move(con.a);
      if (slots.b)
        move(con.b);
      if (slots.c)
        move(con.c);
      if (joinedFar[k]) {
        if (con.a.entity == id)
          con.a.entity = newId;
        if (con.b.entity == id)
          con.b.entity = newId;
      }
    }
    // A midpoint of the line becomes a symmetric of its outer ends.
    if (line)
      for (sketch::Constraint& con : constraints)
        if (con.kind == K::Midpoint && con.b.entity == id) {
          sketch::Constraint sym{K::Symmetric, {id, 0}, {newId, 1}};
          sym.c = con.a;
          sym.driven = con.driven;
          con = sym;
        }
    // The far end's coordinate expressions go with it (an ellipse has
    // none).
    if (auto it = entityExprs.find(id); it != entityExprs.end() && !ellArc) {
      const std::vector<std::string> farFields =
          line ? std::vector<std::string>{"bx", "by"}
               : std::vector<std::string>{"end_angle_deg"};
      for (const std::string& f : farFields)
        if (auto fi = it->second.find(f); fi != it->second.end()) {
          entityExprs[newId][f] = fi->second;
          it->second.erase(fi);
        }
    }
  }
  // A circle became an arc: an expression on its start or end angle cannot
  // have existed, and its centre and radius keep theirs.

  if (!trim) {
    // The joints. A line's pieces stay collinear (the H/V the line carried,
    // else parallel); an arc's share the centre (concentric), so the radius
    // follows the joint.
    if (line) {
      added.push_back({K::Coincident, {id, 1}, {newId, 0}, 0.0});
      bool axis = false;
      for (const sketch::Constraint& con : constraints)
        if ((con.kind == K::Horizontal || con.kind == K::Vertical) &&
            con.a.entity == id && con.b.entity == 0) {
          added.push_back({con.kind, {newId, 0}, {0, 0}, 0.0});
          axis = true;
        }
      if (!axis)
        added.push_back({K::Parallel, {id, 0}, {newId, 0}, 0.0});
    } else {
      added.push_back({K::Coincident, {id, 2}, {newId, 1}, 0.0});
      if (circle) {
        // Joined at both cuts, a concentric would repeat one equation of
        // the second coincident, which PlaneGCS reports as redundant. Two
        // arcs through the same two points and tangent at one of them are
        // one circle, with no configuration where that degenerates (an
        // equal radius would, with the cuts opposite each other).
        added.push_back({K::Coincident, {newId, 2}, {id, 1}, 0.0});
        added.push_back({K::Tangent, {id, 0}, {newId, 0}, 0.0});
      } else if (ellipse) {
        // The circle's joints, and the two axis ends of piece 2 farthest
        // from the cuts held on piece 1's ellipse: a concentric would
        // leave cuts a diameter apart one equation short (the second cut
        // is the first's mirror), and an axis end near a cut repeats it.
        added.push_back({K::Coincident, {newId, 2}, {id, 1}, 0.0});
        added.push_back({K::Tangent, {id, 0}, {newId, 0}, 0.0});
        const auto& g = std::get<sketch::EllipseArc>(pieces[0]);
        for (uint8_t w : FarAxisEnds(g.startParam, g.endParam, 2))
          added.push_back({K::PointOnLine, {newId, w}, {id, 0}, 0.0});
      } else {
        added.push_back({K::Concentric, {id, 0}, {newId, 0}, 0.0});
        if (ellArc) {
          // The concentric and the joint leave piece 2's ellipse one
          // turn (or, tied by a major end, one minor radius) from piece
          // 1's: an axis end coincident pins it. Not the end the cut is
          // near -- there turning the ellipse slides the joint along it,
          // so the joint would not hold the turn -- and an equal radius
          // fails there too.
          const auto& g = std::get<sketch::EllipseArc>(pieces[0]);
          const double t = g.endParam;
          const double sn = std::sin(t), cs = std::cos(t);
          const uint8_t w = g.rMajor * sn * sn >= g.rMinor * cs * cs
                                ? sketch::kEllipseMajorPos
                                : sketch::kEllipseMinorPos;
          added.push_back({K::Coincident, {newId, w}, {id, w}, 0.0});
        }
      }
    }
    // Where each joint is held: coincident with another curve's end (or a
    // point) there, replacing the point-on-curve that held that end on this
    // curve; else on the crossing curve; else it slides.
    for (size_t j = 0; j < at.size(); j++) {
      const sketch::PointRef joint =
          closed ? sketch::PointRef{id, uint8_t(j == 0 ? 1 : 2)}
                 : sketch::PointRef{id, farEnd};
      HoldJoint(*this, joint, at[j], crossing[j], {id, newId}, added);
    }
  }
  constraints.insert(constraints.end(), added.begin(), added.end());

  // A linked pattern or mirror of the curve replicates both pieces; a
  // circular pattern centred on the far end follows it.
  for (sketch::DerivedOp& op : derived) {
    if (op.sourceSketchId == 0 &&
        std::find(op.sourceIds.begin(), op.sourceIds.end(), id) !=
            op.sourceIds.end())
      op.sourceIds.push_back(newId);
    if (!closed && op.centerEntity == id && op.centerWhich == farEnd)
      op.centerEntity = newId;
  }
  if (!derived.empty())
    RegenerateDerived();
  return {id, newId};
}

namespace {
// Why spline `id` of `sk` cannot be cut at parameter `u`, keeping `keep`
// (SplitSplineAt's): "" when it can.
std::string SplineCutRefusal(const SketchFeature& sk, uint32_t id, double u,
                             int keep) {
  const size_t idx = sk.IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return "no sketch entity with id " + std::to_string(id);
  const auto* sp = std::get_if<sketch::BSpline>(&sk.entities[idx]);
  if (!sp)
    return "entity " + std::to_string(id) + " is not a spline";
  const std::string name = "spline " + std::to_string(id);
  const auto cut = sketch::CutSpline(*sp, u);
  if (!cut)
    return "the cut is at an end of " + name + ", which splits nothing";
  const size_t lo = keep == 2 ? cut->before : 0;
  const size_t hi = keep == 1 ? cut->before : cut->pieces.size();
  if (lo >= hi)
    return "the cut leaves nothing of " + name;
  std::vector<bool> kept(sp->poles.size(), false);
  for (size_t i = lo; i < hi; i++) {
    if (cut->pieces[i].spline.poles.size() > 255)
      return "a piece of " + name + " would carry " +
             std::to_string(cut->pieces[i].spline.poles.size()) +
             " poles, past the 255 a sketch spline holds";
    for (int src : cut->pieces[i].source)
      if (src >= 0)
        kept[static_cast<size_t>(src)] = true;
  }
  for (const sketch::DerivedOp& op : sk.derived)
    if (op.centerEntity == id && op.centerWhich < kept.size() &&
        !kept[op.centerWhich])
      return "a linked pattern is centred on pole " +
             std::to_string(op.centerWhich) + " of " + name +
             ", which the cut replaces: centre it elsewhere, then split";
  return {};
}

// What a cut of spline `id` of `sk` at parameter `u`, keeping `keep`, does
// with what the spline carries, decided before anything moves: where each
// pole goes, the end each tangent or curvature is joined at, the piece each
// point on the spline lies on, and what is dropped (one reason per dropped
// constraint, then the pole expressions). SplitSplineAt's transfer, and its
// dry run SplitDropsAt; `cut` is empty when the cut cannot be made.
struct SplineCutPlan {
  std::optional<sketch::SplineCut> cut;
  size_t lo = 0, hi = 0;
  // Where each original pole went: (piece, which), or nowhere (replaced).
  std::vector<std::optional<std::pair<size_t, uint8_t>>> where;
  std::vector<int> joinedAt, onPiece;
  std::vector<bool> dropOf; // per constraint: true = it is dropped
  std::vector<SketchFeature::CutDrop> dropped;
};

SplineCutPlan PlanSplineCut(const SketchFeature& sk, uint32_t id, double u,
                            int keep) {
  using K = sketch::ConstraintKind;
  SplineCutPlan plan;
  const size_t idx = sk.IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return plan;
  const auto* sp = std::get_if<sketch::BSpline>(&sk.entities[idx]);
  if (!sp)
    return plan;
  const sketch::BSpline& original = *sp;
  plan.cut = sketch::CutSpline(original, u);
  if (!plan.cut)
    return plan;
  const sketch::SplineCut& cut = *plan.cut;
  const size_t n = original.poles.size();
  const size_t lo = plan.lo = keep == 2 ? cut.before : 0;
  const size_t hi = plan.hi = keep == 1 ? cut.before : cut.pieces.size();
  auto& where = plan.where;
  where.assign(n, std::nullopt);
  for (size_t i = lo; i < hi; i++) {
    const std::vector<int>& src = cut.pieces[i].source;
    for (size_t k = 0; k < src.size(); k++)
      if (src[k] >= 0 && !where[static_cast<size_t>(src[k])])
        where[static_cast<size_t>(src[k])] = {i, static_cast<uint8_t>(k)};
  }
  const auto& constraints = sk.constraints;
  const auto& entities = sk.entities;
  const auto isLineId = [&](uint32_t e) {
    if (sketch::IsDatum(e))
      return e != sketch::kOrigin;
    const size_t i = sk.IndexOfEntity(e);
    return i != std::numeric_limits<size_t>::max() &&
           std::holds_alternative<sketch::Line>(entities[i]);
  };
  // The end each tangent or curvature on the spline is joined at (as the
  // solver reads a joint), and which kept piece each point on the spline
  // lies on.
  std::vector<int>& joinedAt = plan.joinedAt;
  std::vector<int>& onPiece = plan.onPiece;
  joinedAt.assign(constraints.size(), -1);
  onPiece.assign(constraints.size(), -1);
  const std::vector<uint8_t> ends = sketch::EndsOf(original);
  const auto isEnd = [](const std::vector<uint8_t>& es, uint8_t w) {
    return std::find(es.begin(), es.end(), w) != es.end();
  };
  for (size_t k = 0; k < constraints.size(); k++) {
    const sketch::Constraint& t = constraints[k];
    if (t.kind == K::PointOnLine && t.b.entity == id && t.a.entity != id) {
      const size_t ai = sk.IndexOfEntity(t.a.entity);
      const glm::dvec2 q = sketch::IsDatum(t.a.entity)
                               ? sketch::DatumPointUV(t.a.entity, t.a.which)
                           : ai == std::numeric_limits<size_t>::max()
                               ? glm::dvec2(0.0)
                               : sketch::EntityPointUV(entities[ai], t.a.which);
      double best = std::numeric_limits<double>::infinity();
      for (size_t i = lo; i < hi; i++) {
        const auto nr = sketch::NearestOnCurve(cut.pieces[i].spline, q);
        if (nr && nr->distance < best) {
          best = nr->distance;
          onPiece[k] = static_cast<int>(i);
        }
      }
      // On the part a fillet removed: nothing of the curve is there.
      if (best > 1e-6 * (1.0 + sketch::CurveLength(original)))
        onPiece[k] = -2;
      continue;
    }
    if ((t.kind != K::Tangent && t.kind != K::Curvature) ||
        (t.a.entity == id) == (t.b.entity == id))
      continue;
    const uint32_t other = t.a.entity == id ? t.b.entity : t.a.entity;
    const size_t oi = sk.IndexOfEntity(other);
    if (oi == std::numeric_limits<size_t>::max())
      continue;
    const std::vector<uint8_t> otherEnds = sketch::EndsOf(entities[oi]);
    for (const sketch::Constraint& c : constraints) {
      if (c.kind != K::Coincident)
        continue;
      bool found = false;
      for (const auto& [p, q] : {std::pair{c.a, c.b}, std::pair{c.b, c.a}})
        if (p.entity == id && isEnd(ends, p.which) && q.entity == other &&
            isEnd(otherEnds, q.which)) {
          joinedAt[k] = p.which;
          found = true;
          break;
        }
      if (found)
        break;
    }
  }

  // What the transfer cannot keep.
  using Drop = SketchFeature::CutDrop;
  plan.dropOf.assign(constraints.size(), false);
  for (size_t k = 0; k < constraints.size(); k++) {
    const sketch::Constraint& con = constraints[k];
    const PointSlots slots = PointSlotsOf(con, isLineId(con.c.entity));
    std::vector<size_t> gone;
    const auto check = [&](const sketch::PointRef& r) {
      if (r.entity == id && (r.which >= n || !where[r.which]))
        gone.push_back(r.which);
    };
    if (slots.a)
      check(con.a);
    if (slots.b)
      check(con.b);
    if (slots.c)
      check(con.c);
    Drop drop;
    drop.constraint = static_cast<int>(k);
    drop.kind = con.kind;
    drop.driven = con.driven;
    drop.value =
        con.driven ? sketch::MeasureDimension(entities, con).value_or(con.value)
                   : con.value;
    drop.spline = id;
    if (!gone.empty()) {
      std::sort(gone.begin(), gone.end());
      gone.erase(std::unique(gone.begin(), gone.end()), gone.end());
      drop.where = Drop::Where::Poles;
      drop.poles = gone;
    } else if (joinedAt[k] >= 0) {
      const size_t w = static_cast<size_t>(joinedAt[k]);
      if (w < n && where[w])
        continue;
      drop.where = Drop::Where::RemovedEnd;
    } else if (onPiece[k] == -2) {
      drop.where = Drop::Where::RemovedPart;
    } else {
      continue;
    }
    plan.dropOf[k] = true;
    plan.dropped.push_back(std::move(drop));
  }
  // Pole expressions follow their poles; a replaced pole's is dropped.
  if (auto it = sk.entityExprs.find(id); it != sk.entityExprs.end())
    for (const auto& [field, expr] : it->second) {
      const auto pf = sketch::PoleField(field);
      if (!pf || pf->first >= n || !where[pf->first]) {
        Drop drop;
        drop.spline = id;
        drop.field = field;
        if (pf)
          drop.poles = {pf->first};
        plan.dropped.push_back(std::move(drop));
      }
    }
  return plan;
}
} // namespace

std::vector<SketchFeature::CutDrop>
SketchFeature::SplitDropsAt(uint32_t id, glm::dvec2 at) const {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return {};
  const auto* sp = std::get_if<sketch::BSpline>(&entities[idx]);
  if (!sp)
    return {};
  const double u = sketch::SplineParamNearest(*sp, at);
  if (!SplineCutRefusal(*this, id, u, 0).empty())
    return {};
  return PlanSplineCut(*this, id, u, 0).dropped;
}

std::vector<uint32_t>
SketchFeature::SplitSplineAt(uint32_t id, double u, glm::dvec2 at,
                             uint32_t crossing, int keep, CutReport* report,
                             sketch::PointRef* cutEnd, std::string* whyNot) {
  using K = sketch::ConstraintKind;
  const auto fail = [&](const std::string& why) -> std::vector<uint32_t> {
    if (whyNot)
      *whyNot = why;
    return {};
  };
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return fail("no sketch entity with id " + std::to_string(id));
  const auto* sp = std::get_if<sketch::BSpline>(&entities[idx]);
  if (!sp)
    return fail("entity " + std::to_string(id) + " is not a spline");
  if (std::string why = SplineCutRefusal(*this, id, u, keep); !why.empty())
    return fail(why);
  const sketch::BSpline original = *sp;
  const size_t n = original.poles.size();
  const bool closed = sketch::SplineClosed(original);
  // Everything decided before anything moves (the dry run's plan).
  SplineCutPlan plan = PlanSplineCut(*this, id, u, keep);
  const auto& cut = plan.cut;
  const size_t lo = plan.lo, hi = plan.hi;
  const auto& where = plan.where;
  const std::vector<int>& joinedAt = plan.joinedAt;
  const std::vector<int>& onPiece = plan.onPiece;

  // The pieces: the longest kept keeps the id. AddEntity may reallocate
  // `entities`: nothing above is dereferenced past here.
  std::vector<sketch::BSpline> kept;
  for (size_t i = lo; i < hi; i++)
    kept.push_back(cut->pieces[i].spline);
  const size_t keeper = lo + sketch::KeeperOf(kept);
  std::vector<uint32_t> ids(cut->pieces.size(), 0);
  ids[keeper] = id;
  sketch::BSpline first = cut->pieces[keeper].spline;
  first.id = id;
  entities[idx] = first;
  for (size_t i = lo; i < hi; i++)
    if (i != keeper) {
      ids[i] = AddEntity(cut->pieces[i].spline);
      splitFrom[ids[i]] = id;
    }
  const auto refOf = [&](size_t pole) -> std::optional<sketch::PointRef> {
    if (pole >= n || !where[pole])
      return std::nullopt;
    return sketch::PointRef{ids[where[pole]->first], where[pole]->second};
  };

  const auto isLineId = [&](uint32_t e) {
    if (sketch::IsDatum(e))
      return e != sketch::kOrigin;
    const size_t i = IndexOfEntity(e);
    return i != std::numeric_limits<size_t>::max() &&
           std::holds_alternative<sketch::Line>(entities[i]);
  };

  // The transfer: what the plan drops goes, the rest is re-pointed.
  std::vector<sketch::Constraint> survivors;
  survivors.reserve(constraints.size());
  for (size_t k = 0; k < constraints.size(); k++) {
    if (plan.dropOf[k])
      continue;
    sketch::Constraint con = constraints[k];
    const PointSlots slots = PointSlotsOf(con, isLineId(con.c.entity));
    const auto map = [&](sketch::PointRef& r) {
      if (r.entity == id)
        if (const auto to = refOf(r.which))
          r = *to;
    };
    if (slots.a)
      map(con.a);
    if (slots.b)
      map(con.b);
    if (slots.c)
      map(con.c);
    if (joinedAt[k] >= 0) {
      const auto to = refOf(static_cast<size_t>(joinedAt[k]));
      (con.a.entity == id ? con.a : con.b).entity = to->entity;
    } else if (onPiece[k] >= 0) {
      con.b.entity = ids[static_cast<size_t>(onPiece[k])];
    }
    survivors.push_back(con);
  }
  constraints = std::move(survivors);

  // Pole expressions follow their poles; a replaced pole's is dropped (the
  // plan named it).
  if (auto it = entityExprs.find(id); it != entityExprs.end()) {
    std::map<std::string, std::string> old = std::move(it->second);
    entityExprs.erase(it);
    for (const auto& [field, expr] : old) {
      const auto pf = sketch::PoleField(field);
      const auto to = pf ? refOf(pf->first) : std::nullopt;
      if (to)
        entityExprs[to->entity]["p" + std::to_string(to->which) +
                                (pf->second ? "x" : "y")] = expr;
    }
  }

  // The joints between the kept pieces, as smooth as the curve was there.
  std::vector<sketch::Constraint> added;
  const auto last = [&](size_t i) {
    return static_cast<uint8_t>(cut->pieces[i].spline.poles.size() - 1);
  };
  for (size_t i = lo; i + 1 < hi; i++) {
    added.push_back({K::Coincident, {ids[i], last(i)}, {ids[i + 1], 0}, 0.0});
    if (cut->joints[i] == sketch::PieceJoint::Smooth)
      added.push_back(
          {K::SplineJoint, {ids[i], last(i)}, {ids[i + 1], 0}, 0.0});
    else if (cut->joints[i] == sketch::PieceJoint::G1)
      added.push_back({K::Tangent, {ids[i], 0}, {ids[i + 1], 0}, 0.0});
  }
  std::vector<uint32_t> order(ids.begin() + static_cast<std::ptrdiff_t>(lo),
                              ids.begin() + static_cast<std::ptrdiff_t>(hi));
  if (keep == 0) {
    // A closed spline's seam: its pieces' outer ends, C0 as it was.
    if (closed)
      added.push_back(
          {K::Coincident, {ids[hi - 1], last(hi - 1)}, {ids[lo], 0}, 0.0});
    HoldJoint(*this, {ids[cut->before - 1], last(cut->before - 1)}, at,
              crossing, order, added);
  }
  constraints.insert(constraints.end(), added.begin(), added.end());
  if (cutEnd)
    *cutEnd = keep == 1 ? sketch::PointRef{ids[hi - 1], last(hi - 1)}
                        : sketch::PointRef{ids[lo], 0};

  // A linked pattern or mirror of the spline repeats every piece; one
  // centred on a pole follows it.
  for (sketch::DerivedOp& op : derived) {
    if (op.sourceSketchId == 0 &&
        std::find(op.sourceIds.begin(), op.sourceIds.end(), id) !=
            op.sourceIds.end())
      for (uint32_t pid : order)
        if (pid != id)
          op.sourceIds.push_back(pid);
    if (op.centerEntity == id)
      if (const auto to = refOf(op.centerWhich)) {
        op.centerEntity = to->entity;
        op.centerWhich = to->which;
      }
  }
  if (!derived.empty())
    RegenerateDerived();
  if (report) {
    report->replaced.push_back({id, order});
    report->dropped.insert(report->dropped.end(), plan.dropped.begin(),
                           plan.dropped.end());
  }
  return order;
}

void SketchFeature::DropEndRefs(uint32_t id, uint8_t which) {
  using K = sketch::ConstraintKind;
  const auto isEnd = [&](const sketch::PointRef& r) {
    return r.entity == id && r.which == which;
  };
  const auto isLineId = [&](uint32_t e) {
    const size_t i = IndexOfEntity(e);
    return sketch::IsDatum(e)
               ? e != sketch::kOrigin
               : i != std::numeric_limits<size_t>::max() &&
                     std::holds_alternative<sketch::Line>(entities[i]);
  };
  // The curves joined at the end, and what else was coincident with it.
  std::set<uint32_t> joined;
  std::vector<sketch::PointRef> chained;
  for (const sketch::Constraint& c : constraints)
    if (c.kind == K::Coincident) {
      if (isEnd(c.a) && !isEnd(c.b)) {
        joined.insert(c.b.entity);
        chained.push_back(c.b);
      } else if (isEnd(c.b) && !isEnd(c.a)) {
        joined.insert(c.a.entity);
        chained.push_back(c.a);
      }
    }
  std::vector<sketch::Constraint> kept;
  for (const sketch::Constraint& c : constraints) {
    const PointSlots slots = PointSlotsOf(c, isLineId(c.c.entity));
    if ((slots.a && isEnd(c.a)) || (slots.b && isEnd(c.b)) ||
        (slots.c && isEnd(c.c)))
      continue;
    if ((c.kind == K::Tangent || c.kind == K::Curvature) &&
        ((c.a.entity == id && joined.count(c.b.entity)) ||
         (c.b.entity == id && joined.count(c.a.entity))))
      continue;
    kept.push_back(c);
  }
  for (size_t i = 1; i < chained.size(); i++)
    kept.push_back({K::Coincident, chained[i - 1], chained[i], 0.0});
  constraints = std::move(kept);
}

bool SketchFeature::TrimBracket(uint32_t id, glm::dvec2 clickUV, glm::dvec2& a,
                                glm::dvec2& ab, double& tLo,
                                double& tHi) const {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return false;
  auto* line = std::get_if<sketch::Line>(&entities[idx]);
  if (!line)
    return false;
  a = line->a;
  ab = line->b - line->a;
  const double len2 = glm::dot(ab, ab);
  if (len2 < 1e-12)
    return false;

  // Cut parameters along [a,b]: interior intersections with other lines, and
  // where circles/arcs cross the line (so a curve laid over a line splits it).
  std::vector<double> cuts = {0.0, 1.0};
  for (const auto& e : entities) {
    if (sketch::EntityId(e) == id)
      continue;
    if (auto* o = std::get_if<sketch::Line>(&e)) {
      if (auto t = sketch::SegmentIntersect(a, line->b, o->a, o->b))
        if (*t > 1e-4 && *t < 1.0 - 1e-4)
          cuts.push_back(*t);
    } else if (auto* c = std::get_if<sketch::Circle>(&e)) {
      for (double t : LineCircleParams(a, ab, c->center, c->radius))
        cuts.push_back(t);
    } else if (auto* ar = std::get_if<sketch::Arc>(&e)) {
      for (double t : LineCircleParams(a, ab, ar->center, ar->radius)) {
        const glm::dvec2 p = a + t * ab;
        if (AngleInArc(std::atan2(p.y - ar->center.y, p.x - ar->center.x), *ar))
          cuts.push_back(t);
      }
    }
  }
  std::sort(cuts.begin(), cuts.end());
  cuts.erase(
      std::unique(cuts.begin(), cuts.end(),
                  [](double x, double y) { return std::abs(x - y) < 1e-4; }),
      cuts.end());

  const double tClick = glm::clamp(glm::dot(clickUV - a, ab) / len2, 0.0, 1.0);
  tLo = 0.0;
  tHi = 1.0;
  for (size_t i = 0; i + 1 < cuts.size(); i++) {
    if (tClick >= cuts[i] - 1e-6 && tClick <= cuts[i + 1] + 1e-6) {
      tLo = cuts[i];
      tHi = cuts[i + 1];
      break;
    }
  }
  return true;
}

std::optional<std::pair<glm::dvec2, glm::dvec2>>
SketchFeature::TrimSpanAt(uint32_t id, glm::dvec2 clickUV) const {
  glm::dvec2 a, ab;
  double tLo, tHi;
  if (!TrimBracket(id, clickUV, a, ab, tLo, tHi))
    return std::nullopt;
  return std::make_pair(a + tLo * ab, a + tHi * ab);
}

bool SketchFeature::TrimLineAt(uint32_t id, glm::dvec2 clickUV,
                               std::string* whyNot) {
  if (std::string by = GeneratedBy(id); !by.empty()) {
    if (whyNot)
      *whyNot = GeneratedRefusal(id, by, "trim");
    return false;
  }
  glm::dvec2 a, ab;
  double tLo, tHi;
  if (!TrimBracket(id, clickUV, a, ab, tLo, tHi))
    return false;
  auto at = [&](double t) { return a + t * ab; };
  if (tLo <= 1e-4 && tHi >= 1.0 - 1e-4) {
    DeleteEntity(id); // no bracketing cut — remove the whole line
    return true;
  }
  // Split off the clicked interval [tLo, tHi] and delete just that piece.
  uint32_t clicked = id;
  if (tHi < 1.0 - 1e-4)
    SplitLineForTrim(id, at(tHi)); // id becomes [0, tHi]
  if (tLo > 1e-4)
    clicked = SplitLineForTrim(id, at(tLo)); // new piece is [tLo, tHi]
  DeleteEntity(clicked);
  return true;
}

namespace {
// What TrimCurveAt removes for a click on circle/arc `idx` at `clickUV`: the
// curve's centre and radius, its angular window [base, base + span) (a full
// circle, or the arc's own sweep), and the bracketed span [lo, hi] as offsets
// from base (hi may pass 2 pi on a circle, the span wrapping through base).
// `whole` = nothing brackets the click: the whole curve goes.
struct CurveBracket {
  glm::dvec2 center{0.0};
  double radius = 0.0, base = 0.0, span = 0.0, lo = 0.0, hi = 0.0;
  bool isCircle = false, whole = false;
};
std::optional<CurveBracket>
BracketCurve(const std::vector<sketch::Entity>& entities, size_t idx,
             glm::dvec2 clickUV) {
  CurveBracket b;
  const uint32_t id = sketch::EntityId(entities[idx]);
  if (auto* c = std::get_if<sketch::Circle>(&entities[idx])) {
    b.center = c->center;
    b.radius = c->radius;
    b.base = 0.0;
    b.span = 2.0 * M_PI;
    b.isCircle = true;
  } else if (auto* ar = std::get_if<sketch::Arc>(&entities[idx])) {
    b.center = ar->center;
    b.radius = ar->radius;
    b.base = ar->startAngle;
    b.span = ar->endAngle - ar->startAngle;
  } else {
    return std::nullopt; // not a curve
  }
  const glm::dvec2 center = b.center;
  const double radius = b.radius, base = b.base, span = b.span;
  const bool isCircle = b.isCircle;

  auto rel = [&](double ang) { // ang → offset in [0, 2π) from base
    double x = ang - base;
    while (x < 0.0)
      x += 2.0 * M_PI;
    while (x >= 2.0 * M_PI)
      x -= 2.0 * M_PI;
    return x;
  };

  // Interior cut offsets, plus the window ends (a circle wraps; an arc
  // doesn't).
  std::vector<double> cuts;
  if (!isCircle) {
    cuts.push_back(0.0);
    cuts.push_back(span);
  }
  for (const auto& e : entities) {
    if (sketch::EntityId(e) == id)
      continue;
    // Crossings from lines, other circles, and arcs alike — circles laid
    // over a circle split it just like lines do.
    std::vector<double> angles;
    if (auto* o = std::get_if<sketch::Line>(&e)) {
      angles = LineCircleAngles(center, radius, o->a, o->b);
    } else if (auto* oc = std::get_if<sketch::Circle>(&e)) {
      angles = CircleCircleAngles(center, radius, oc->center, oc->radius);
    } else if (auto* oa = std::get_if<sketch::Arc>(&e)) {
      for (double ang :
           CircleCircleAngles(center, radius, oa->center, oa->radius)) {
        const glm::dvec2 p(center.x + (radius * std::cos(ang)),
                           center.y + (radius * std::sin(ang)));
        if (AngleInArc(std::atan2(p.y - oa->center.y, p.x - oa->center.x), *oa))
          angles.push_back(ang);
      }
    } else {
      continue;
    }
    for (double ang : angles) {
      double off = rel(ang);
      if (off > 1e-4 && off < span - 1e-4)
        cuts.push_back(off);
      else if (isCircle && off <= 1e-4)
        cuts.push_back(off); // keep a crossing exactly at base for circles
    }
  }
  std::sort(cuts.begin(), cuts.end());
  cuts.erase(
      std::unique(cuts.begin(), cuts.end(),
                  [](double x, double y) { return std::abs(x - y) < 1e-4; }),
      cuts.end());

  const double click =
      rel(std::atan2(clickUV.y - center.y, clickUV.x - center.x));

  if (isCircle) {
    if (cuts.size() < 2) { // not enough crossings to bracket a span
      b.whole = true;
      b.lo = 0.0;
      b.hi = 2.0 * M_PI;
      return b;
    }
    // The cyclic interval [cuts[i], cuts[i+1]] holding the click.
    for (size_t i = 0; i < cuts.size(); i++) {
      double lo = cuts[i];
      double hi = (i + 1 < cuts.size()) ? cuts[i + 1] : cuts[0] + 2.0 * M_PI;
      if (click + (click < lo ? 2.0 * M_PI : 0.0) >= lo - 1e-6 &&
          click + (click < lo ? 2.0 * M_PI : 0.0) <= hi + 1e-6) {
        b.lo = lo;
        b.hi = hi;
        return b;
      }
    }
    return std::nullopt;
  }

  // Arc: bracket the click between adjacent cuts (which include the
  // endpoints).
  b.lo = 0.0;
  b.hi = span;
  for (size_t i = 0; i + 1 < cuts.size(); i++)
    if (click >= cuts[i] - 1e-6 && click <= cuts[i + 1] + 1e-6) {
      b.lo = cuts[i];
      b.hi = cuts[i + 1];
      break;
    }
  b.whole = b.lo <= 1e-4 && b.hi >= span - 1e-4;
  return b;
}
} // namespace

std::optional<sketch::Arc>
SketchFeature::TrimCurveSpanAt(uint32_t id, glm::dvec2 clickUV) const {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return std::nullopt;
  const auto b = BracketCurve(entities, idx, clickUV);
  if (!b)
    return std::nullopt;
  return sketch::Arc{b->center, b->radius, b->base + b->lo, b->base + b->hi};
}

bool SketchFeature::TrimCurveAt(uint32_t id, glm::dvec2 clickUV,
                                std::string* whyNot) {
  const size_t idx = IndexOfEntity(id);
  if (idx == std::numeric_limits<size_t>::max())
    return false;
  if (std::string by = GeneratedBy(id); !by.empty()) {
    if (whyNot)
      *whyNot = GeneratedRefusal(id, by, "trim");
    return false;
  }
  const auto b = BracketCurve(entities, idx, clickUV);
  if (!b)
    return false;
  if (b->whole) {
    DeleteEntity(id);
    return true;
  }
  const bool construction = sketch::IsConstruction(entities[idx]);
  auto makeArc = [&](double offLo, double offHi) {
    sketch::Entity e =
        sketch::Arc{b->center, b->radius, b->base + offLo, b->base + offHi};
    sketch::SetConstruction(e, construction);
    return e;
  };

  if (b->isCircle) {
    // Keep the complement as one arc (from the upper cut CCW around to the
    // lower cut).
    entities[idx] = makeArc(b->hi, b->lo + 2.0 * M_PI);
    sketch::SetEntityId(entities[idx], id);
    return true;
  }

  // Arc. A span at one end goes with that end and its constraints; the
  // middle is cut out through Split's transfer, so the far survivor takes
  // the far end's constraints. Trim ties the survivors to nothing.
  const bool keepStart = b->lo > 1e-4, keepEnd = b->hi < b->span - 1e-4;
  const auto pointAt = [&](double off) {
    const double ang = b->base + off;
    return b->center + b->radius * glm::dvec2(std::cos(ang), std::sin(ang));
  };
  if (keepStart && keepEnd) {
    const std::vector<uint32_t> ids =
        SplitAt(id, {pointAt(b->hi)}, {0}, /*trim=*/true);
    if (ids.size() != 2)
      return false;
    // Exactly the far arc the cut made: the split read the angle back from
    // the cut point.
    const size_t endIdx = IndexOfEntity(ids[1]), startIdx = IndexOfEntity(id);
    entities[endIdx] = makeArc(b->hi, b->span);
    sketch::SetEntityId(entities[endIdx], ids[1]);
    entities[startIdx] = makeArc(0.0, b->lo);
    sketch::SetEntityId(entities[startIdx], id);
    return true;
  }
  if (keepStart) {
    DropEndRefs(id, 2);
    entities[idx] = makeArc(0.0, b->lo);
  } else {
    DropEndRefs(id, 1);
    entities[idx] = makeArc(b->hi, b->span);
  }
  sketch::SetEntityId(entities[idx], id);
  return true;
}

int SketchFeature::TrimAlongPath(const std::vector<glm::dvec2>& path,
                                 std::vector<sketch::Entity>* removed) {
  // Entities a trim must not touch: generated by a linked derived op
  // (re-stamped from their source every regeneration) or projected.
  std::set<uint32_t> owned;
  for (const auto& op : derived)
    for (const auto& in : op.instances)
      owned.insert(in.genId);
  for (const auto& ext : external)
    owned.insert(ext.genIds.begin(), ext.genIds.end());
  const auto trimmable = [&](const sketch::Entity& e) {
    return (std::holds_alternative<sketch::Line>(e) ||
            std::holds_alternative<sketch::Circle>(e) ||
            std::holds_alternative<sketch::Arc>(e)) &&
           !owned.count(sketch::EntityId(e));
  };

  // Every crossing of the path with a trimmable entity, in path order.
  struct Crossing {
    double s = 0.0; // segment index + parameter along it
    glm::dvec2 p{0.0};
    uint32_t id = 0;
  };
  std::vector<Crossing> crossings;
  double extent = 1.0;
  for (const auto& e : entities)
    for (const glm::dvec2& q : sketch::TessellateEntity(e))
      extent = std::max({extent, std::abs(q.x), std::abs(q.y)});
  for (size_t i = 0; i + 1 < path.size(); i++) {
    const glm::dvec2 p0 = path[i], d = path[i + 1] - path[i];
    if (glm::dot(d, d) < 1e-24)
      continue;
    for (const auto& e : entities) {
      if (!trimmable(e))
        continue;
      const uint32_t id = sketch::EntityId(e);
      std::vector<double> ts;
      if (const auto* l = std::get_if<sketch::Line>(&e)) {
        if (const auto t =
                sketch::SegmentIntersect(p0, path[i + 1], l->a, l->b))
          ts.push_back(*t);
      } else if (const auto* c = std::get_if<sketch::Circle>(&e)) {
        ts = LineCircleParams(p0, d, c->center, c->radius);
      } else if (const auto* a = std::get_if<sketch::Arc>(&e)) {
        for (double t : LineCircleParams(p0, d, a->center, a->radius)) {
          const glm::dvec2 q = p0 + t * d;
          if (AngleInArc(std::atan2(q.y - a->center.y, q.x - a->center.x), *a))
            ts.push_back(t);
        }
      }
      for (double t : ts)
        crossings.push_back({static_cast<double>(i) + t, p0 + t * d, id});
    }
  }
  std::stable_sort(
      crossings.begin(), crossings.end(),
      [](const Crossing& x, const Crossing& y) { return x.s < y.s; });

  // The entity a crossing lies on NOW: the one it was found on while that
  // still passes through it, else whichever piece of the split does (a
  // split keeps the id on its first piece). None: an earlier crossing has
  // removed the span it was on.
  const double tol = 1e-7 * extent;
  const auto onEntity = [&](const sketch::Entity& e, glm::dvec2 p) {
    if (const auto* l = std::get_if<sketch::Line>(&e)) {
      const glm::dvec2 ab = l->b - l->a;
      const double len2 = glm::dot(ab, ab);
      if (len2 < 1e-24)
        return false;
      const double t = glm::dot(p - l->a, ab) / len2;
      if (t < -1e-9 || t > 1.0 + 1e-9)
        return false;
      return glm::length(l->a + t * ab - p) < tol;
    }
    if (const auto* c = std::get_if<sketch::Circle>(&e))
      return std::abs(glm::length(p - c->center) - c->radius) < tol;
    if (const auto* a = std::get_if<sketch::Arc>(&e))
      return std::abs(glm::length(p - a->center) - a->radius) < tol &&
             AngleInArc(std::atan2(p.y - a->center.y, p.x - a->center.x), *a);
    return false;
  };
  int count = 0;
  for (const Crossing& x : crossings) {
    uint32_t id = 0;
    const size_t at = IndexOfEntity(x.id);
    if (at != std::numeric_limits<size_t>::max() &&
        onEntity(entities[at], x.p)) {
      id = x.id;
    } else {
      for (const auto& e : entities)
        if (trimmable(e) && onEntity(e, x.p)) {
          id = sketch::EntityId(e);
          break;
        }
    }
    if (id == 0)
      continue;
    const sketch::Entity& e = entities[IndexOfEntity(id)];
    const bool line = std::holds_alternative<sketch::Line>(e);
    if (removed != nullptr) {
      if (line) {
        if (const auto span = TrimSpanAt(id, x.p))
          removed->push_back(sketch::Line{span->first, span->second});
      } else if (const auto arc = TrimCurveSpanAt(id, x.p)) {
        removed->push_back(*arc);
      }
    }
    if (line ? TrimLineAt(id, x.p) : TrimCurveAt(id, x.p))
      count++;
  }
  return count;
}

std::vector<uint32_t>
SketchFeature::MirrorEntities(const std::vector<uint32_t>& sourceIds,
                              uint32_t axisLineId, bool link) {
  std::vector<uint32_t> generated;
  // Axis geometry comes from the datum helpers for the X/Y axes, else from the
  // axis line entity. A linked Mirror op references axisLineId either way.
  glm::dvec2 a, b;
  if (sketch::IsDatum(axisLineId)) {
    const auto ep = sketch::DatumAxisEndpoints(axisLineId);
    a = ep.first;
    b = ep.second;
  } else {
    const size_t axisIdx = IndexOfEntity(axisLineId);
    if (axisIdx == std::numeric_limits<size_t>::max())
      return generated;
    auto* axis = std::get_if<sketch::Line>(&entities[axisIdx]);
    if (!axis)
      return generated;
    a = axis->a;
    b = axis->b;
  }

  if (!link) {
    // One-shot bake: free reflected copies, no record.
    for (uint32_t sid : sourceIds) {
      const size_t si = IndexOfEntity(sid);
      if (si == std::numeric_limits<size_t>::max() || sid == axisLineId)
        continue;
      generated.push_back(AddEntity(sketch::ReflectEntity(entities[si], a, b)));
    }
    return generated;
  }

  // Linked (v51): a Mirror derived op — replayed each regeneration, so the
  // copies track their sources AND the axis. Replaces the old
  // symmetry-constraint fan-out (which flooded the constraint list and
  // fought the solver on arcs — FreeCAD issue #13551).
  sketch::DerivedOp op;
  op.kind = sketch::DerivedKind::Mirror;
  for (uint32_t sid : sourceIds)
    if (sid != axisLineId && IndexOfEntity(sid) != SIZE_MAX)
      op.sourceIds.push_back(sid);
  if (op.sourceIds.empty())
    return generated;
  op.axisEntity = axisLineId;
  derived.push_back(op);
  RegenerateDerived();
  for (const auto& in : derived.back().instances)
    generated.push_back(in.genId);
  return generated;
}

std::string SketchFeature::GeneratedBy(uint32_t id) const {
  for (const auto& op : derived)
    for (const auto& in : op.instances)
      if (in.genId == id)
        switch (op.kind) {
        case sketch::DerivedKind::LinearPattern:
        case sketch::DerivedKind::CircularPattern:
          return "a linked pattern";
        case sketch::DerivedKind::Mirror:
          return "a linked mirror";
        case sketch::DerivedKind::LinkedCopy:
          return "a linked copy";
        }
  for (const auto& ext : external)
    for (uint32_t g : ext.genIds)
      if (g == id)
        return ext.kind == sketch::ExternalKind::Section ? "a section"
                                                         : "a projection";
  return {};
}

uint32_t SketchFeature::FilletCorner(uint32_t id1, uint32_t id2, double radius,
                                     std::optional<glm::dvec2> nearUV,
                                     std::string* whyNot, double* largestFit,
                                     CutReport* report) {
  using K = sketch::ConstraintKind;
  if (largestFit)
    *largestFit = 0.0;
  const auto fail = [&](const std::string& why) -> uint32_t {
    if (whyNot)
      *whyNot = why;
    return 0;
  };
  if (!(radius > 0.0) || !std::isfinite(radius))
    return fail("the fillet radius must be positive");
  const size_t i1 = IndexOfEntity(id1), i2 = IndexOfEntity(id2);
  if (i1 == std::numeric_limits<size_t>::max())
    return fail("no sketch entity with id " + std::to_string(id1));
  if (i2 == std::numeric_limits<size_t>::max())
    return fail("no sketch entity with id " + std::to_string(id2));
  if (id1 == id2)
    return fail("a fillet rounds the corner of two different curves; both "
                "ids are " +
                std::to_string(id1));
  const auto kindOf = [&](size_t i) -> std::string {
    const sketch::Entity& e = entities[i];
    const std::string id = std::to_string(sketch::EntityId(e));
    if (std::holds_alternative<sketch::Line>(e) ||
        std::holds_alternative<sketch::Arc>(e) ||
        std::holds_alternative<sketch::EllipseArc>(e))
      return {};
    const char* takes = "(a fillet takes lines, arcs, elliptical arcs and "
                        "open splines that share an end)";
    if (const auto* bs = std::get_if<sketch::BSpline>(&e)) {
      if (!sketch::EndsOf(e).empty())
        return {};
      return "spline " + id + " is " +
             (sketch::SplineClosed(*bs) ? "closed"
                                        : "too short to be a curve") +
             ", which has no end to round " + takes;
    }
    const char* what = std::holds_alternative<sketch::Circle>(e) ? "a circle"
                       : std::holds_alternative<sketch::Ellipse>(e)
                           ? "an ellipse"
                       : std::holds_alternative<sketch::Point>(e) ? "a point"
                                                                  : "a label";
    return "entity " + id + " is " + what + ", which has no end to round " +
           takes;
  };
  for (size_t i : {i1, i2})
    if (std::string why = kindOf(i); !why.empty())
      return fail(why);
  for (uint32_t id : {id1, id2})
    if (std::string by = GeneratedBy(id); !by.empty())
      return fail("entity " + std::to_string(id) + " is generated by " + by +
                  "; fillet its source, or delete the operation to free the "
                  "copies");

  // The shared end: the pair of ends (one per curve) that coincide. Two
  // pairs (an arc closing a line) need `near` to say which.
  const std::vector<sketch::SharedEnd> shared =
      sketch::SharedEnds(entities[i1], entities[i2]);
  if (shared.empty())
    return fail("entities " + std::to_string(id1) + " and " +
                std::to_string(id2) +
                " share no end (within 1e-4 mm); no corner to round");
  const auto at = [](glm::dvec2 p) {
    return "(" + units::FormatNumber(p.x) + ", " + units::FormatNumber(p.y) +
           ")";
  };
  sketch::SharedEnd corner = shared[0];
  if (shared.size() > 1) {
    if (!nearUV)
      return fail("entities " + std::to_string(id1) + " and " +
                  std::to_string(id2) + " share two ends, at " +
                  at(shared[0].at) + " and " + at(shared[1].at) +
                  "; give near to say which corner to round");
    for (const sketch::SharedEnd& s : shared)
      if (glm::length(s.at - *nearUV) < glm::length(corner.at - *nearUV))
        corner = s;
  }
  const uint8_t w1 = corner.w1, w2 = corner.w2;

  // Everything is computed and checked before the first entity changes.
  const auto geo =
      sketch::FilletOfCurves(entities[i1], w1, entities[i2], w2, radius);
  if (!geo) {
    if (!geo.error().tooLarge)
      return fail(geo.error().why);
    const double largest =
        sketch::LargestFillet(entities[i1], w1, entities[i2], w2, radius);
    if (largestFit)
      *largestFit = largest;
    if (largest <= 0.0)
      return fail(geo.error().why);
    return fail(units::FormatNumber(radius) + " mm does not fit this corner; " +
                units::FormatNumber(largest) + " mm is the largest that does");
  }
  const glm::dvec2 C = geo->corner;
  // A spline is cut at its tangent point, its corner side removed: checked
  // here, so a cut that cannot be made changes nothing.
  const bool spline1 = std::holds_alternative<sketch::BSpline>(entities[i1]);
  const bool spline2 = std::holds_alternative<sketch::BSpline>(entities[i2]);
  const auto keepOf = [](uint8_t w) { return w == 0 ? 2 : 1; };
  for (const auto& [sp, id, param, w] :
       {std::tuple{spline1, id1, geo->param1, w1},
        std::tuple{spline2, id2, geo->param2, w2}})
    if (sp)
      if (std::string why = SplineCutRefusal(*this, id, param, keepOf(w));
          !why.empty())
        return fail(why);

  // Trim each curve to its tangent point (ids and construction kept).
  entities[i1] = geo->trimmed1;
  entities[i2] = geo->trimmed2;

  // A fillet must NEVER rotate a line or move an arc's circle -- it only
  // trims to the tangent points. But a curve can be held only *through the
  // corner* (the owner's staircase: L3 is vertical merely because its top
  // shares X with the corner, via a point-pair vertical). Trimming moves the
  // corner ends, so those constraints would drag the curve with them.
  //
  // So a CONSTRUCTION point stays at the old corner C, every constraint that
  // named either corner end is re-pointed onto it, and it is held on each
  // line's line and each arc's circle: every curve keeps exactly where it
  // ran, for any orientation. AddEntity may reallocate `entities`: nothing
  // above is dereferenced past here.
  sketch::Point cornerPt{C};
  cornerPt.construction = true;
  const uint32_t pId = AddEntity(cornerPt);

  // Only a slot that names a POINT is re-pointed. A line's corner end is
  // {line, 0} or {line, 1}, and so is the WHOLE line in a curve slot (a
  // tangent, the curve of a point-on-line, a one-line horizontal): moving
  // those onto the point turned a rectangle's fourth fillet into "tangent
  // ... got a point and an arc", the three before it having left their
  // constraints on line 0's ends.
  const auto isLine = [&](uint32_t id) {
    const size_t i = IndexOfEntity(id);
    return i != std::numeric_limits<size_t>::max() &&
           std::holds_alternative<sketch::Line>(entities[i]);
  };
  const auto pointSlots = [&](const sketch::Constraint& con) {
    return PointSlotsOf(con, isLine(con.c.entity));
  };
  const auto repoint = [&](sketch::PointRef& r) {
    if ((r.entity == id1 && r.which == w1) ||
        (r.entity == id2 && r.which == w2)) {
      r = {pId, 0};
      return true;
    }
    return false;
  };
  std::vector<bool> moved(constraints.size(), false);
  for (size_t k = 0; k < constraints.size(); k++) {
    sketch::Constraint& con = constraints[k];
    const auto slots = pointSlots(con);
    bool m = false;
    if (slots.a)
      m |= repoint(con.a);
    if (slots.b)
      m |= repoint(con.b);
    if (slots.c)
      m |= repoint(con.c);
    moved[k] = m;
  }
  // The old corner coincident is now P=P, and where three ends were joined
  // pairwise two coincidents became one and the same -- or, where a chain
  // of them ran through both corner ends, a loop through the point: drop
  // the self-coincidents and every re-pointed coincident joining two points
  // already joined, which would read as redundant.
  {
    using Key = std::pair<uint32_t, uint8_t>;
    std::map<Key, Key> parent;
    const std::function<Key(Key)> find = [&](Key k) {
      auto it = parent.find(k);
      if (it == parent.end() || it->second == k)
        return k;
      return it->second = find(it->second);
    };
    const auto join = [&](const sketch::Constraint& con) {
      const Key ra = find({con.a.entity, con.a.which});
      const Key rb = find({con.b.entity, con.b.which});
      if (ra == rb)
        return false;
      parent[ra] = rb;
      return true;
    };
    for (size_t k = 0; k < constraints.size(); k++)
      if (constraints[k].kind == K::Coincident && !moved[k])
        join(constraints[k]);
    std::vector<sketch::Constraint> kept;
    kept.reserve(constraints.size());
    for (size_t k = 0; k < constraints.size(); k++) {
      const sketch::Constraint& con = constraints[k];
      if (con.kind == K::Coincident) {
        if (con.a.entity == con.b.entity && con.a.which == con.b.which)
          continue;
        if (moved[k] && !join(con))
          continue;
      }
      kept.push_back(con);
    }
    constraints = std::move(kept);
  }

  // Each spline cut back to its tangent point; the arc joins the end the
  // cut leaves.
  sketch::PointRef end1{id1, w1}, end2{id2, w2};
  if (spline1)
    SplitSplineAt(id1, geo->param1, geo->t1, 0, keepOf(w1), report, &end1);
  if (spline2)
    SplitSplineAt(id2, geo->param2, geo->t2, 0, keepOf(w2), report, &end2);

  const uint32_t arcId = AddEntity(geo->arc);

  // Everything from here is added by THIS fillet call — the only constraints
  // the prune below is allowed to touch (pre-existing user constraints are
  // never removed).
  const size_t addedFrom = constraints.size();

  // Join the trimmed ends to the arc's; tangency at each shared end does the
  // rest (the solver reads it as the angle there, for any pair of curves).
  const bool s1 = geo->arcStartsAtT1;
  constraints.push_back(
      {K::Coincident, end1, {arcId, s1 ? uint8_t(1) : uint8_t(2)}, 0.0});
  constraints.push_back(
      {K::Coincident, end2, {arcId, s1 ? uint8_t(2) : uint8_t(1)}, 0.0});
  constraints.push_back({K::Tangent, {end1.entity, 0}, {arcId, 0}, 0.0});
  constraints.push_back({K::Tangent, {end2.entity, 0}, {arcId, 0}, 0.0});

  // The corner point stays on each line's line, each arc's circle and each
  // elliptical arc's ellipse, which locks them as they were. A spline needs
  // no lock: nothing of it runs past its tangent point.
  if (!spline1)
    constraints.push_back({K::PointOnLine, {pId, 0}, {id1, 0}, 0.0});
  if (!spline2)
    constraints.push_back({K::PointOnLine, {pId, 0}, {id2, 0}, 0.0});
  // Two splines and nothing re-pointed: the corner point holds nothing.
  if (std::none_of(constraints.begin(), constraints.end(),
                   [&](const sketch::Constraint& c) {
                     return c.a.entity == pId || c.b.entity == pId ||
                            c.c.entity == pId;
                   }))
    entities.erase(entities.begin() +
                   static_cast<std::ptrdiff_t>(IndexOfEntity(pId)));

  // Add-then-prune: in a richly-constrained corner the fillet's own web (arc
  // tangency + endpoint coincidents + the point-on-line direction locks) can
  // over-determine the corner, so a fillet-added constraint can be REDUNDANT
  // (dependent on the rest). PlaneGCS reports redundants as "conflicting",
  // a spurious red flag on a sketch that is geometrically fine.
  //
  // Solve and drop exactly one flagged constraint that WE added this call —
  // never a pre-existing user constraint — keeping the removal only when it
  // leaves the sketch clean AT THE SAME DEGREES OF FREEDOM. A genuinely-
  // redundant constraint can't change the solution (DOF unchanged), so the
  // geometry and every direction lock are preserved; a load-bearing one would
  // free a DOF and is restored. Try the auxiliary point-on-line locks before
  // the geometric tangency/coincidence. Skip if the base solve fails.
  auto flaggedSet = [](const sketch::SolveResult& r) {
    std::set<size_t> f(r.conflictingConstraints.begin(),
                       r.conflictingConstraints.end());
    f.insert(r.redundantConstraints.begin(), r.redundantConstraints.end());
    return f;
  };
  sketch::Solver base;
  base.Load(*this);
  const sketch::SolveResult r0 = base.Solve();
  const std::set<size_t> flagged0 = flaggedSet(r0);
  if (r0.ok && !flagged0.empty()) {
    const int baseDof = r0.dof;
    // Removal preference: auxiliary point-on-line first, then tangent, then
    // coincidence (drop the least structural constraint that resolves it).
    auto rank = [&](size_t i) {
      switch (constraints[i].kind) {
      case K::PointOnLine:
        return 0;
      case K::Tangent:
        return 1;
      default:
        return 2; // Coincident
      }
    };
    std::vector<size_t> cands;
    for (size_t i : flagged0)
      if (i >= addedFrom)
        cands.push_back(i);
    std::sort(cands.begin(), cands.end(),
              [&](size_t a, size_t b) { return rank(a) < rank(b); });
    for (size_t idx : cands) {
      const sketch::Constraint saved = constraints[idx];
      constraints.erase(constraints.begin() + idx);
      sketch::Solver t;
      t.Load(*this);
      const sketch::SolveResult r1 = t.Solve();
      if (r1.ok && flaggedSet(r1).empty() && r1.dof == baseDof)
        break; // redundant constraint dropped; the sketch reads clean
      constraints.insert(constraints.begin() + idx, saved); // keep it
    }
  }
  return arcId;
}

void SketchFeature::RemoveDerivedOp(size_t opIndex) {
  if (opIndex >= derived.size())
    return;
  // Delete the generated entities (DeleteEntity also drops their constraints),
  // then drop the op record.
  for (const auto& in : derived[opIndex].instances)
    DeleteEntity(in.genId);
  derived.erase(derived.begin() + opIndex);
}

size_t SketchFeature::AddExternalGeometry(const ElementRef& ref,
                                          sketch::ExternalKind kind) {
  sketch::ExternalGeom e;
  e.ref = ref;
  e.kind = kind;
  external.push_back(std::move(e)); // projected on the next Execute
  return external.size() - 1;
}

size_t SketchFeature::AddSectionGeometry(std::vector<uint64_t> bodies,
                                         double toleranceMm,
                                         sketch::SectionFit fit) {
  sketch::ExternalGeom e;
  e.kind = sketch::ExternalKind::Section;
  e.sectionBodies = std::move(bodies);
  e.toleranceMm = toleranceMm;
  e.fit = fit;
  external.push_back(std::move(e)); // cut on the next Execute
  return external.size() - 1;
}

void SketchFeature::RemoveExternalGeometry(size_t extIndex) {
  if (extIndex >= external.size())
    return;
  for (uint32_t id : external[extIndex].genIds)
    DeleteEntity(id);
  external.erase(external.begin() + extIndex);
  // What was traced over it stays drawn, its record gone; the later
  // sections' records follow their index down.
  std::erase_if(traced, [&](const sketch::TracedFrom& t) {
    return t.section == extIndex;
  });
  for (sketch::TracedFrom& t : traced)
    if (t.section > extIndex)
      t.section--;
}

namespace {

// Refreshes `ext`'s generated entities in place from `proj`: reuses the
// existing ids (so a user's constraints to them survive), creating/deleting
// entities only when the projected count changes.
void RefreshGenerated(SketchFeature& sk, sketch::ExternalGeom& ext,
                      std::vector<sketch::Entity> proj) {
  for (size_t i = 0; i < proj.size(); i++) {
    const size_t existing =
        i < ext.genIds.size() ? sk.IndexOfEntity(ext.genIds[i]) : SIZE_MAX;
    if (existing != SIZE_MAX) {
      sketch::SetEntityId(proj[i], ext.genIds[i]);
      sk.entities[existing] = std::move(proj[i]);
    } else if (i < ext.genIds.size() && ext.genIds[i] != 0) {
      // Its id kept, the entity drawn again: a file that lost the drawn
      // entities (they are outputs) reads back as it was saved, and a
      // constraint naming one still finds it.
      sketch::SetEntityId(proj[i], ext.genIds[i]);
      sk.entities.push_back(std::move(proj[i]));
    } else {
      const uint32_t id = sk.AddEntity(std::move(proj[i]));
      if (i < ext.genIds.size())
        ext.genIds[i] = id;
      else
        ext.genIds.push_back(id);
    }
  }
  while (ext.genIds.size() > proj.size()) {
    sk.DeleteEntity(ext.genIds.back());
    ext.genIds.pop_back();
  }
}

// A section of the bodies before the sketch by its plane, refitted
// (docs/sketching/README.md#a-section-into-a-sketch). Empty on success, else
// why, naming what is missing.
std::string RegenerateSection(SketchFeature& sk, const RegenContext& ctx,
                              sketch::ExternalGeom& ext) {
  std::vector<const Body*> bodies;
  if (ext.sectionBodies.empty()) {
    for (const Body& b : ctx.bodies)
      if (!b.reference)
        bodies.push_back(&b);
    if (bodies.empty())
      return "the section has no body before this sketch to cut";
  } else {
    for (uint64_t id : ext.sectionBodies) {
      const size_t before = bodies.size();
      for (const Body& b : ctx.bodies)
        if (b.createdBy == id)
          bodies.push_back(&b);
      if (bodies.size() == before) {
        const Feature* f = ctx.FindById(id);
        return "the section's body " +
               (f != nullptr ? "'" + f->GetName() + "' (feature " +
                                   std::to_string(id) + ")"
                             : "of feature " + std::to_string(id)) +
               " is not before this sketch" +
               (f != nullptr ? std::string(" or makes no body")
                             : std::string(": the feature is gone"));
      }
    }
  }
  glm::dvec3 lo(std::numeric_limits<double>::infinity()),
      hi(-std::numeric_limits<double>::infinity());
  for (const Body* b : bodies) {
    glm::dvec3 a, z;
    if (BodyBounds(*b, a, z)) {
      lo = glm::min(lo, a);
      hi = glm::max(hi, z);
    }
  }
  const double diagonal = lo.x <= hi.x ? glm::length(hi - lo) : 0.0;
  const double tol = ext.toleranceMm > 0.0
                         ? ext.toleranceMm
                         : sketch::DefaultSectionTolerance(diagonal);
  if (!(tol > 0.0))
    return "the section's bodies have no size to derive a tolerance from";
  // The B-Rep curves sampled well inside the tolerance, so what is measured
  // against them is the fit's deviation and not the sampling's.
  const sketch::SectionCut cut =
      sketch::CutBodies(bodies, sk.plane, tol * 0.05);
  if (!cut.error.empty())
    return cut.error;
  if (cut.chains.empty())
    return "the sketch's plane cuts none of the section's bodies (move the "
           "sketch's plane into them)";
  sketch::FittedSection fitted =
      sketch::FitSection(cut.chains, ext.fit, tol, ext.detail);
  for (sketch::Entity& e : fitted.entities)
    sketch::SetConstruction(e, true);
  ext.cut = cut.chains;
  ext.pieces = std::move(fitted.pieces);
  ext.usedToleranceMm = tol;
  ext.deviationMm = fitted.deviation;
  ext.sectionChains = static_cast<int>(cut.chains.size());
  ext.sectionOpen = static_cast<int>(
      std::count_if(cut.chains.begin(), cut.chains.end(),
                    [](const sketch::CutChain& c) { return !c.closed; }));
  RefreshGenerated(sk, ext, std::move(fitted.entities));
  return {};
}

} // namespace

bool SketchFeature::RegenerateExternal(const RegenContext& ctx) {
  // Every projection of an imported element the file no longer holds: all
  // named in one error, not the first.
  std::vector<std::string> lost;
  for (auto& ext : external) {
    if (ext.kind == sketch::ExternalKind::Section) {
      if (const std::string why = RegenerateSection(*this, ctx, ext);
          !why.empty()) {
        SetError(why);
        return false;
      }
      continue;
    }
    // An entity of another part's sketch, copied by a Derived
    // (docs/modeling/derived.md#sketches): put onto this plane as it is,
    // construction or not, so a profile can be drawn of it. Solver-fixed
    // like every projection; its source owns it.
    if (ext.kind == sketch::ExternalKind::Edge) {
      if (const auto* dv = dynamic_cast<const DerivedFeature*>(
              ctx.FindById(ext.ref.featureId))) {
        const DerivedSketch* copied = nullptr;
        const sketch::Entity* entity = nullptr;
        if (dv->ResolveSketchEntity(ext.ref.name, copied, entity)) {
          std::vector<sketch::Entity> proj;
          if (auto e = sketch::ProjectEntity(*entity, dv->PlacedPlane(*copied),
                                             plane))
            proj.push_back(std::move(*e));
          RefreshGenerated(*this, ext, std::move(proj));
          continue;
        }
        if (!dv->sketchSnapshot.empty() &&
            std::count(ext.ref.name.begin(), ext.ref.name.end(), '/') == 2) {
          SetError("external geometry '" + ext.ref.name +
                   "' names no entity "
                   "of the sketches '" +
                   dv->GetName() +
                   "' copies (the source sketch lost it; break the link or "
                   "re-project)");
          return false;
        }
      }
    }
    // A feature can create SEVERAL bodies (an Import, a Derived copy of a
    // multi-body part): the element lives on whichever of them resolves the
    // name, not on the first one. Taking the first left every element of a
    // derived servo's second body "no longer exists".
    const bool face = ext.kind == sketch::ExternalKind::Face;
    const Body* body = nullptr;
    std::optional<int> idx;
    bool anyBody = false;
    for (const Body& b : ctx.bodies) {
      if (b.createdBy != ext.ref.featureId)
        continue;
      anyBody = true;
      idx = face ? b.elementMap.Resolve(ext.ref.name)
                 : b.elementMap.ResolveEdge(ext.ref.name);
      if (idx) {
        body = &b;
        break;
      }
    }
    if (!anyBody) {
      SetError("external geometry's body no longer exists");
      return false;
    }
    // An imported file's own element is named by its place in the file, and
    // a changed file renumbers: what is under the name must still be what
    // was projected, or the one element that is takes the reference. Never
    // the element that now holds the index.
    if (ext.print && ext.print->element != ext.ref.name)
      ext.print.reset(); // taken for another name: the reference was re-picked
    if (ext.print && sketch::IsFileOwn(ctx, ext.ref.name)) {
      std::optional<sketch::ElementPrint> now;
      if (body != nullptr)
        now = sketch::PrintAt(*body, face, *idx, ext.ref.name);
      glm::dvec3 lo, hi;
      if (body != nullptr)
        body->shape.GetBoundingBox(lo, hi);
      const double diagonal =
          body != nullptr ? std::max(1.0, glm::length(hi - lo)) : 1.0;
      if (!now || !sketch::SamePrint(*ext.print, *now, diagonal)) {
        const auto found =
            sketch::FindPrinted(ctx, ext.ref.featureId, face, *ext.print);
        if (found.size() == 1) {
          ext.ref.name = found.front().name; // the same element, renumbered
          ext.print->element = ext.ref.name;
          body = found.front().body;
          idx = found.front().index;
        } else {
          lost.push_back(std::string(face ? "face" : "edge") + " `" +
                         ext.ref.name + "` (" +
                         sketch::Describe(*ext.print, face) + ")");
          continue;
        }
      }
    }
    if (body == nullptr) {
      SetError(topo::UnresolvedReason(ctx, ext.ref,
                                      face ? topo::ElementKind::Face
                                           : topo::ElementKind::Edge,
                                      "external geometry"));
      return false;
    }
    if (!ext.print && sketch::IsFileOwn(ctx, ext.ref.name))
      ext.print = sketch::PrintAt(*body, face, *idx, ext.ref.name);
    std::vector<sketch::Entity> proj =
        sketch::ProjectElement(body->shape, ext.kind, *idx, plane);
    for (sketch::Entity& e : proj)
      sketch::SetConstruction(e, true);
    RefreshGenerated(*this, ext, std::move(proj));
  }
  if (!lost.empty()) {
    std::string list;
    for (size_t i = 0; i < lost.size(); i++)
      list += (i == 0 ? "" : i + 1 == lost.size() ? " and " : ", ") + lost[i];
    SetError("projected " + list + (lost.size() == 1 ? " is" : " are") +
             " no longer in the imported file; re-pick " +
             (lost.size() == 1 ? "it" : "them"));
    return false;
  }
  return true;
}

// Resolves a face ElementRef to a work plane: find the body the referenced
// feature produced whose element map still holds the name, then extract the
// planar face's frame. nullopt if the name no longer resolves (deleted /
// renamed element) or the face isn't planar. Shared with the up-to-face
// extrude end condition (M3.3).
std::optional<SketchPlane> ResolveFacePlane(const RegenContext& ctx,
                                            const ElementRef& ref) {
  for (const Body& body : ctx.bodies) {
    if (body.createdBy != ref.featureId) {
      continue;
    }
    const auto idx = body.elementMap.Resolve(ref.name);
    if (!idx) {
      continue;
    }
    glm::dvec3 center, normal, uAxis;
    if (body.shape.FacePlane(*idx, center, normal, uAxis)) {
      return SketchPlane(center, normal, uAxis);
    }
  }
  return std::nullopt;
}

namespace {

// What of a sketch lies outside the model space (core/ModelSpace.h): its
// plane's origin, or a coordinate, size or angle of an entity. A sketch at
// 2^64 mm reached OpenCASCADE's loft and crashed it (a damaged file found
// it: docs/versioning/README.md#reader-fuzzing); it is refused here
// instead, naming the value, as a Hole or a Pattern refuses one.
std::string OutsideModelSpace(const SketchPlane& plane,
                              const std::vector<sketch::Entity>& entities) {
  const auto vec = [](const glm::dvec3& v) {
    return InModelSpace(v.x) && InModelSpace(v.y) && InModelSpace(v.z);
  };
  if (!vec(plane.GetOrigin()))
    return "its plane's origin";
  for (const sketch::Entity& e : entities) {
    std::vector<double> values;
    const auto uv = [&](const glm::dvec2& p) {
      values.push_back(p.x);
      values.push_back(p.y);
    };
    std::visit(
        [&](const auto& x) {
          using T = std::decay_t<decltype(x)>;
          if constexpr (std::is_same_v<T, sketch::Point>) {
            uv(x.p);
          } else if constexpr (std::is_same_v<T, sketch::Line>) {
            uv(x.a);
            uv(x.b);
          } else if constexpr (std::is_same_v<T, sketch::Circle>) {
            uv(x.center);
            values.push_back(x.radius);
          } else if constexpr (std::is_same_v<T, sketch::Arc>) {
            uv(x.center);
            values.insert(values.end(), {x.radius, x.startAngle, x.endAngle});
          } else if constexpr (std::is_same_v<T, sketch::Ellipse>) {
            uv(x.center);
            values.insert(values.end(), {x.rMajor, x.rMinor, x.rotation});
          } else if constexpr (std::is_same_v<T, sketch::EllipseArc>) {
            uv(x.center);
            values.insert(values.end(), {x.rMajor, x.rMinor, x.rotation,
                                         x.startParam, x.endParam});
          } else if constexpr (std::is_same_v<T, sketch::BSpline>) {
            for (const glm::dvec2& p : x.poles)
              uv(p);
          } else if constexpr (std::is_same_v<T, sketch::Text>) {
            uv(x.anchor);
            values.insert(values.end(), {x.height, x.angle, x.spacing});
          }
        },
        e);
    for (double v : values)
      if (!InModelSpace(v))
        return "entity " + std::to_string(sketch::EntityId(e)) + " (" +
               std::to_string(v) + ")";
  }
  return "";
}

} // namespace

bool SketchFeature::Execute(RegenContext& ctx) {
  m_settled = false;
  if (faceRef.IsSet()) {
    const auto p = ResolveFacePlane(ctx, faceRef);
    if (!p) {
      SetError(topo::UnresolvedReason(ctx, faceRef, topo::ElementKind::Face,
                                      "attached face"));
      return false;
    }
    plane = *p;
  } else if (planeRef != 0) {
    // A datum plane, another sketch's plane, or a Frame's XY plane (X as u):
    // the three things a primitive can stand on besides a face or a world
    // plane (docs/modeling/README.md#primitives). Whichever it is, a missing
    // or failed one is this sketch's error -- never the world plane.
    const Feature* ref = ctx.FindById(planeRef);
    if (ref == nullptr) {
      const std::string unpublished =
          datumframe::WhyNotPublished(ctx, planeRef);
      SetError("the plane this sketch is on (feature " +
               std::to_string(planeRef) + ") is " +
               (unpublished.empty() ? std::string("gone or suppressed")
                                    : "not published: " + unpublished));
      return false;
    }
    if (!ref->GetError().empty()) {
      SetError("the plane this sketch is on, '" + ref->GetName() +
               "', failed: " + ref->GetError());
      return false;
    }
    if (const auto* datum = dynamic_cast<const DatumPlaneFeature*>(ref)) {
      plane = datum->OutputPlane();
    } else if (const auto* sk = dynamic_cast<const SketchFeature*>(ref)) {
      plane = sk->plane;
    } else if (const auto* fr = dynamic_cast<const FrameFeature*>(ref)) {
      plane = SketchPlane(fr->Origin(), fr->ZAxis(), fr->XAxis());
    } else if (const auto* dv = dynamic_cast<const DerivedFeature*>(ref)) {
      // Another part's sketch, copied (docs/modeling/derived.md#sketches):
      // its plane, where the copy is placed, so this sketch follows it.
      const DerivedSketch* copied = dv->FindSketch(planeRefSketch);
      if (copied == nullptr) {
        std::string have;
        for (const DerivedSketch& c : dv->sketchSnapshot)
          have += (have.empty() ? "" : ", ") + c.name + " (" +
                  std::to_string(c.sourceSketch) + ")";
        SetError("the plane this sketch is on is a copied sketch of '" +
                 dv->GetName() + "' that it no longer carries (" +
                 (planeRefSketch == 0
                      ? std::string("it copies several, and "
                                    "none was named")
                      : "sketch " + std::to_string(planeRefSketch)) +
                 "; it copies: " + (have.empty() ? "no sketch" : have) + ")");
        return false;
      }
      plane = dv->PlacedPlane(*copied);
    } else {
      SetError("the plane this sketch is on, '" + ref->GetName() + "', is a " +
               ref->TypeName() +
               ", not a DatumPlane, Sketch, Frame or a Derived copy of a "
               "sketch");
      return false;
    }
  }

  if (const std::string where = OutsideModelSpace(plane, entities);
      !where.empty()) {
    SetError(where + " is outside the " +
             std::to_string(static_cast<long>(kModelSpaceMm)) +
             " mm model space (core/ModelSpace.h)");
    return false;
  }

  // Cross-sketch linked copies re-sync from their (already executed) source.
  for (auto& op : derived) {
    if (op.kind != sketch::DerivedKind::LinkedCopy || op.sourceSketchId == 0)
      continue;
    const auto* src =
        dynamic_cast<const SketchFeature*>(ctx.FindById(op.sourceSketchId));
    if (src == nullptr) {
      SetError("linked-copy source sketch is gone - break the link to keep "
               "the copies as free geometry");
      return false;
    }
    if (!ReplayLinkedCopyFrom(op, *src)) {
      SetError("a linked-copy source entity no longer exists in '" +
               src->GetName() + "' - break the link or re-copy");
      return false;
    }
  }

  // Live external geometry: re-project each reference onto the (possibly moved)
  // plane so the projected construction entities track their source.
  if (!external.empty() && !RegenerateExternal(ctx))
    return false;

  // A text label that cannot be laid out — an unknown font, a character its
  // font has no glyph for — is this sketch's error, named, rather than a
  // label that quietly builds with letters missing
  // (docs/sketching/README.md#text).
  for (const sketch::Entity& e : entities) {
    const auto* text = std::get_if<sketch::Text>(&e);
    if (text == nullptr)
      continue;
    if (auto geo = sketch::BuildTextGeometry(*text); !geo) {
      SetError("text \"" + text->text + "\": " + geo.error());
      return false;
    }
  }

  // A constraint the solver cannot represent (a file written by hand, or by
  // a build that accepted it) solves as if it were not there. Say so: the
  // sketch looks constrained and is not (docs/sketching/README.md#refusals).
  // add_constraint and the GUI refuse these, so only a loaded sketch has one.
  sketch::Solver solver;
  if (!constraints.empty()) {
    solver.Load(*this);
    const auto& bad = solver.UnsupportedConstraints();
    if (!bad.empty())
      SetWarning("constraint " + std::to_string(bad.front().index) +
                 " is not solved: " + bad.front().reason +
                 (bad.size() > 1
                      ? " (and " + std::to_string(bad.size() - 1) + " more)"
                      : ""));
  }

  const bool exprDriven =
      std::any_of(constraints.begin(), constraints.end(),
                  [](const sketch::Constraint& c) {
                    return sketch::IsDimension(c.kind) && !c.valueExpr.empty();
                  }) ||
      std::any_of(entityExprs.begin(), entityExprs.end(),
                  [](const auto& kv) {
                    return std::any_of(
                        kv.second.begin(), kv.second.end(),
                        [](const auto& fe) { return !fe.second.empty(); });
                  }) ||
      std::any_of(derived.begin(), derived.end(), [](const auto& op) {
        return op.count.Bound() || op.count2.Bound() ||
               !op.scalarExpr.empty() || !op.vecExpr[0].empty() ||
               !op.vecExpr[1].empty() || !op.vec2Expr[0].empty() ||
               !op.vec2Expr[1].empty();
      });
  // A count a variable gave must still be a count: below one there is not
  // even the seed (the loader refuses it in a file for the same reason).
  for (const sketch::DerivedOp& op : derived)
    if (op.count < 1 || op.count2 < 1) {
      SetError("a sketch pattern's count comes out " +
               std::to_string(op.count < 1 ? op.count.value : op.count2.value) +
               (op.count < 1 ? (" ('" + op.count.expr + "')")
                             : (" ('" + op.count2.expr + "')")) +
               "; a pattern needs at least 1");
      return false;
    }
  // With external geometry we always re-solve, so geometry constrained to the
  // (re-projected) references follows when the source moves.
  if (!exprDriven && external.empty()) {
    // Nothing solved; a linked copy's positions are its source's.
    m_settled = std::any_of(derived.begin(), derived.end(),
                            [](const sketch::DerivedOp& op) {
                              return op.kind == sketch::DerivedKind::LinkedCopy;
                            });
    return true;
  }
  // Dimension values and expression-driven entity coordinates were already
  // refreshed from the parameter table by Document::Regenerate (via
  // VisitExprs); re-solve so the rest of the sketch follows (the driven
  // coordinates themselves are solver-fixed and cannot move).
  //
  // The stored geometry was solved for the dimensions' previous values, so
  // what it measures is each one's old value, and the refreshed `value` its
  // new one: a value edit, solved without turning the sketch over
  // (docs/sketching/README.md#solving). Expression-driven coordinates are
  // already written into the entities, so they keep the one jump -- whose
  // result is still checked for a flip.
  //
  // Solved again until the positions hold still, as they do at once when the
  // first solve moved nothing: a solve ends within its tolerance, and one
  // from there may still take a last place. A sketch saved, opened and
  // solved again is then the one that was saved.
  constexpr int kSettlePasses = 4;
  for (int pass = 0; pass < kSettlePasses && !m_settled; pass++) {
    if (pass > 0 || constraints.empty())
      solver.Load(*this); // otherwise loaded above, from the same entities
    std::vector<sketch::ValueChange> changes;
    for (size_t k = 0; k < constraints.size(); k++) {
      const sketch::Constraint& c = constraints[k];
      if (!sketch::IsDimension(c.kind) || c.valueExpr.empty())
        continue;
      if (const auto from = sketch::MeasureDimension(entities, c))
        if (*from != c.value)
          changes.push_back({k, *from, c.value});
    }
    const sketch::EditOutcome edit = solver.SolveValueEdit(changes);
    if (!edit.Accepted()) {
      if (pass > 0)
        return true; // the first solve stands
      // Keep the last good entity positions instead of failing the history —
      // the conflict is the user's to resolve, downstream features can still
      // consume the previous geometry — and say so, so the edit that caused
      // it (set_variable's regen) names the sketch and the dimension.
      const std::string why = edit.refusal + ", keeping the previous geometry";
      SetWarning(GetWarning().empty() ? why : GetWarning() + "; " + why);
      return true;
    }
    const std::vector<sketch::Entity> from = entities;
    solver.WriteBack(entities);
    RegenerateDerived();
    m_settled = entities == from;
  }
  return true;
}

void SketchFeature::VisitExprs(const ExprVisitor& visit) {
  for (size_t k = 0; k < constraints.size(); k++) {
    sketch::Constraint& c = constraints[k];
    const std::string path = "constraints/" + std::to_string(k);
    // A driven dimension has no input -- no expression, no value of its own
    // (docs/sketching/README.md#constraints) -- so it is no slot: the
    // variables lint would otherwise call its measure a literal, and
    // extract_variables hand it an expression the loader refuses.
    if (!sketch::IsDimension(c.kind) || c.driven) {
      continue;
    }
    if (c.kind == sketch::ConstraintKind::Angle) {
      // Angle values are stored in radians, but expressions (like the
      // dimension UI) speak degrees.
      visit(ExprSlot::Radians(c.valueExpr, c.value, path));
    } else {
      visit({c.valueExpr, c.value, ExprQuantity::Length, path});
    }
  }
  // Expression-driven entity coordinates (Decision 2A): surface each
  // (expression, current value) pair and write the evaluated value back into
  // the entity geometry. Because Document::Regenerate runs this refresh
  // before hashing, the updated coordinates are baked into the feature JSON
  // the regen cache keys on — a variable edit invalidates the sketch.
  for (auto& [id, fields] : entityExprs) {
    const size_t idx = IndexOfEntity(id);
    if (idx == std::numeric_limits<size_t>::max()) {
      continue; // stale id (entity deleted out-of-band); harmless
    }
    for (auto& [field, expr] : fields) {
      const auto current = sketch::GetEntityField(entities[idx], field);
      if (!current) {
        continue; // field doesn't apply to this entity kind
      }
      double value = *current;
      visit({expr, value, QuantityOfFieldName(field),
             "entities/" + std::to_string(idx) + "/" + field});
      sketch::SetEntityField(entities[idx], field, value);
    }
  }
  // A pattern's, a mirror's and a linked copy's numbers
  // (docs/sketching/README.md#patterns-that-are-expressions), replayed by
  // RegenerateDerived once the solve has run.
  for (size_t i = 0; i < derived.size(); i++) {
    sketch::DerivedOp& op = derived[i];
    const std::string at = "derived_ops/" + std::to_string(i) + "/";
    const auto vec2d = [&](glm::dvec2& v, std::array<std::string, 2>& t,
                           const std::string& key) {
      for (int c = 0; c < 2; c++)
        visit({t[static_cast<size_t>(c)], v[c], ExprQuantity::Length,
               at + key + "/" + std::to_string(c)});
    };
    switch (op.kind) {
    case sketch::DerivedKind::LinearPattern:
      vec2d(op.vec, op.vecExpr, "vec");
      visit({op.count, at + "count"});
      if (op.count2 > 1 || op.count2.Bound()) {
        vec2d(op.vec2, op.vec2Expr, "vec2");
        visit({op.count2, at + "count2"});
      }
      break;
    case sketch::DerivedKind::CircularPattern:
      if (op.centerEntity == 0)
        vec2d(op.vec, op.vecExpr, "vec");
      visit(ExprSlot::Radians(op.scalarExpr, op.scalar, at + "scalar"));
      visit({op.count, at + "count"});
      break;
    case sketch::DerivedKind::LinkedCopy:
      vec2d(op.vec, op.vecExpr, "vec");
      break;
    case sketch::DerivedKind::Mirror:
      break; // its axis is an entity
    }
  }
}

void SketchFeature::RegenerateDerived() {
  for (auto& op : derived) {
    if (op.kind == sketch::DerivedKind::LinkedCopy && op.sourceSketchId != 0)
      continue; // cross-sketch: replayed in Execute (needs the source)

    // Mirror (v51): resolve the axis endpoints fresh each regen so the
    // copies track it. An unresolvable axis prunes the instances (same as
    // a vanished source).
    glm::dvec2 axisA{0.0}, axisB{0.0};
    if (op.kind == sketch::DerivedKind::Mirror) {
      bool axisOk = false;
      if (sketch::IsDatum(op.axisEntity)) {
        const auto ep = sketch::DatumAxisEndpoints(op.axisEntity);
        axisA = ep.first;
        axisB = ep.second;
        axisOk = true;
      } else {
        const size_t ai = IndexOfEntity(op.axisEntity);
        if (ai != std::numeric_limits<size_t>::max()) {
          if (auto* axis = std::get_if<sketch::Line>(&entities[ai])) {
            axisA = axis->a;
            axisB = axis->b;
            axisOk = true;
          }
        }
      }
      if (!axisOk) {
        for (const auto& in : op.instances)
          DeleteEntity(in.genId);
        op.instances.clear();
        continue;
      }
    }

    // Circular (v51): an optional centre REFERENCE tracks an entity point;
    // fall back to the baked coordinate when unset or unresolvable.
    glm::dvec2 circCenter = op.vec;
    if (op.kind == sketch::DerivedKind::CircularPattern &&
        op.centerEntity != 0) {
      const size_t ci = IndexOfEntity(op.centerEntity);
      if (ci != std::numeric_limits<size_t>::max())
        circCenter = sketch::EntityPointUV(entities[ci], op.centerWhich);
    }

    auto transform = [&](const sketch::Entity& src, int k) -> sketch::Entity {
      if (op.kind == sketch::DerivedKind::LinkedCopy)
        return sketch::TranslateEntity(src, op.vec);
      if (op.kind == sketch::DerivedKind::Mirror)
        return sketch::ReflectEntity(src, axisA, axisB);
      if (op.kind == sketch::DerivedKind::LinearPattern) {
        // 2D grid (v50): the flat instance index k unfolds row-major.
        // count2 == 1 degenerates to the old 1D behavior (k * vec).
        const int col = k % op.count;
        const int row = k / op.count;
        return sketch::TranslateEntity(src,
                                       static_cast<double>(col) * op.vec +
                                           static_cast<double>(row) * op.vec2);
      }
      return sketch::RotateEntity(src, circCenter,
                                  static_cast<double>(k) * op.scalar);
    };
    const int total = op.kind == sketch::DerivedKind::LinearPattern
                          ? op.count.value * std::max(1, op.count2.value)
                      : op.kind == sketch::DerivedKind::Mirror ? 2
                                                               : op.count.value;
    std::vector<sketch::DerivedOp::Inst> keep;
    for (uint32_t sid : op.sourceIds) {
      const size_t si = IndexOfEntity(sid);
      if (si == std::numeric_limits<size_t>::max())
        continue; // source removed → its instances get pruned below
      const sketch::Entity srcCopy = entities[si]; // copy before any AddEntity
      for (int k = 1; k < total; k++) {
        uint32_t genId = 0;
        for (const auto& in : op.instances)
          if (in.sourceId == sid && in.k == k) {
            genId = in.genId;
            break;
          }
        sketch::Entity g = transform(srcCopy, k);
        const size_t gi = (genId != 0) ? IndexOfEntity(genId)
                                       : std::numeric_limits<size_t>::max();
        if (gi != std::numeric_limits<size_t>::max()) {
          sketch::SetEntityId(g, genId); // reuse the entity, keep its id
          entities[gi] = g;
        } else {
          genId = AddEntity(g); // new instance (first regen, or count grew)
        }
        keep.push_back({sid, k, genId});
      }
    }
    // Prune instances no longer produced (count shrank or a source vanished).
    for (const auto& in : op.instances) {
      bool kept = false;
      for (const auto& kp : keep)
        if (kp.genId == in.genId) {
          kept = true;
          break;
        }
      if (!kept)
        DeleteEntity(in.genId);
    }
    op.instances = std::move(keep);
  }
}

bool SketchFeature::ReplayLinkedCopyFrom(sketch::DerivedOp& op,
                                         const SketchFeature& source) {
  std::vector<sketch::DerivedOp::Inst> keep;
  for (uint32_t sid : op.sourceIds) {
    const size_t si = source.IndexOfEntity(sid);
    if (si == std::numeric_limits<size_t>::max())
      return false; // the source entity vanished: the caller errors
    sketch::Entity g = sketch::TranslateEntity(source.entities[si], op.vec);
    uint32_t genId = 0;
    for (const auto& in : op.instances)
      if (in.sourceId == sid && in.k == 1) {
        genId = in.genId;
        break;
      }
    const size_t gi = (genId != 0) ? IndexOfEntity(genId)
                                   : std::numeric_limits<size_t>::max();
    if (gi != std::numeric_limits<size_t>::max()) {
      sketch::SetEntityId(g, genId);
      entities[gi] = g;
    } else {
      genId = AddEntity(g);
    }
    keep.push_back({sid, 1, genId});
  }
  for (const auto& in : op.instances) {
    bool kept = false;
    for (const auto& kp : keep)
      if (kp.genId == in.genId)
        kept = true;
    if (!kept)
      DeleteEntity(in.genId);
  }
  op.instances = std::move(keep);
  return true;
}

void SketchFeature::BreakLink(size_t opIndex) {
  if (opIndex >= derived.size() ||
      derived[opIndex].kind != sketch::DerivedKind::LinkedCopy)
    return;
  derived.erase(derived.begin() + static_cast<long>(opIndex));
}

std::vector<uint32_t>
SketchFeature::AddLinearPattern(const std::vector<uint32_t>& sourceIds,
                                glm::dvec2 step, int count, bool link,
                                glm::dvec2 step2, int count2) {
  std::vector<uint32_t> gen;
  count2 = std::max(1, count2);
  if (count < 2 || sourceIds.empty())
    return gen;
  if (!link) {
    for (uint32_t sid : sourceIds) {
      const size_t si = IndexOfEntity(sid);
      if (si == std::numeric_limits<size_t>::max())
        continue;
      const sketch::Entity srcCopy = entities[si];
      // Row-major grid, skipping the seed cell (0,0).
      for (int row = 0; row < count2; row++)
        for (int col = 0; col < count; col++) {
          if (row == 0 && col == 0)
            continue;
          gen.push_back(AddEntity(sketch::TranslateEntity(
              srcCopy, static_cast<double>(col) * step +
                           static_cast<double>(row) * step2)));
        }
    }
    return gen;
  }
  sketch::DerivedOp op;
  op.kind = sketch::DerivedKind::LinearPattern;
  op.sourceIds = sourceIds;
  op.vec = step;
  op.count = count;
  op.vec2 = step2;
  op.count2 = count2;
  derived.push_back(op);
  RegenerateDerived();
  for (const auto& in : derived.back().instances)
    gen.push_back(in.genId);
  return gen;
}

std::vector<uint32_t> SketchFeature::AddCircularPattern(
    const std::vector<uint32_t>& sourceIds, glm::dvec2 center, double stepAngle,
    int count, bool link, uint32_t centerEntity, uint8_t centerWhich) {
  std::vector<uint32_t> gen;
  if (count < 2 || sourceIds.empty())
    return gen;
  // A referenced centre resolves to its current point for the bake too.
  if (centerEntity != 0) {
    const size_t ci = IndexOfEntity(centerEntity);
    if (ci != std::numeric_limits<size_t>::max())
      center = sketch::EntityPointUV(entities[ci], centerWhich);
  }
  if (!link) {
    for (uint32_t sid : sourceIds) {
      const size_t si = IndexOfEntity(sid);
      if (si == std::numeric_limits<size_t>::max())
        continue;
      const sketch::Entity srcCopy = entities[si];
      for (int k = 1; k < count; k++)
        gen.push_back(AddEntity(sketch::RotateEntity(
            srcCopy, center, static_cast<double>(k) * stepAngle)));
    }
    return gen;
  }
  sketch::DerivedOp op;
  op.kind = sketch::DerivedKind::CircularPattern;
  op.sourceIds = sourceIds;
  op.vec = center;
  op.scalar = stepAngle;
  op.count = count;
  op.centerEntity = centerEntity;
  op.centerWhich = centerWhich;
  derived.push_back(op);
  RegenerateDerived();
  for (const auto& in : derived.back().instances)
    gen.push_back(in.genId);
  return gen;
}

std::vector<uint32_t>
SketchFeature::OffsetChain(const std::vector<uint32_t>& chainIds,
                           double distance, bool joinArc) {
  std::vector<uint32_t> gen;
  std::vector<sketch::Entity> chain;
  for (uint32_t id : chainIds) {
    const size_t i = IndexOfEntity(id);
    if (i != std::numeric_limits<size_t>::max()) {
      // Offsetting reference geometry -- a projected outline, a section
      // (docs/sketching/README.md#a-section-into-a-sketch) -- is how real
      // geometry is made from it, so the chain is read as drawn and the
      // offset is never construction.
      sketch::Entity e = entities[i];
      sketch::SetConstruction(e, false);
      chain.push_back(std::move(e));
    }
  }
  for (auto& e : sketch::OffsetLoop(plane, chain, distance, joinArc))
    gen.push_back(AddEntity(e));
  return gen;
}

bool HasUserGeometry(const SketchFeature& sketch) {
  if (!sketch.derived.empty() || !sketch.images.empty())
    return true;
  std::set<uint32_t> generated;
  for (const sketch::ExternalGeom& ex : sketch.external)
    generated.insert(ex.genIds.begin(), ex.genIds.end());
  for (const sketch::Entity& e : sketch.entities)
    if (generated.find(sketch::EntityId(e)) == generated.end())
      return true;
  return false;
}

namespace sketch {

RescaleOutcome RescaleForFirstDimension(SketchFeature& sk,
                                        const Constraint& dim, double value,
                                        size_t self) {
  using K = ConstraintKind;
  RescaleOutcome out;
  if (!IsDimension(dim.kind) || dim.kind == K::Angle || dim.driven)
    return out;
  // The FIRST dimension only: no other driving one, nothing an expression
  // drives (an expression is a number someone chose, not a rough drawing).
  for (size_t k = 0; k < sk.constraints.size(); k++) {
    if (k == self)
      continue;
    const Constraint& c = sk.constraints[k];
    if ((IsDimension(c.kind) && !c.driven) || !c.valueExpr.empty())
      return out;
  }
  for (const auto& [id, fields] : sk.entityExprs)
    for (const auto& [field, expr] : fields)
      if (!expr.empty())
        return out;
  const auto measured = MeasureDimension(sk.entities, dim);
  if (!measured || !(std::abs(*measured) > 1e-9) || !(std::abs(value) > 0.0))
    return out;
  const double factor = std::abs(value) / std::abs(*measured);
  if (std::abs(factor - 1.0) < 1e-12)
    return out;

  // A linked op with a millimetre parameter would not scale with its
  // sources: refused rather than half-scaled.
  for (const DerivedOp& op : sk.derived) {
    const char* what = nullptr;
    if (op.kind == DerivedKind::LinearPattern)
      what = "a linear pattern's step";
    else if (op.kind == DerivedKind::LinkedCopy)
      what = "a linked copy's offset";
    else if (op.kind == DerivedKind::CircularPattern && op.centerEntity == 0)
      what = "a circular pattern's centre";
    if (what != nullptr) {
      out.why = std::string("not rescaled to the first dimension: ") + what +
                " is in millimetres and would not follow";
      return out;
    }
  }

  // What the scale may not move: projected geometry and linked-copy outputs
  // (owned by their sources).
  std::set<uint32_t> held;
  for (const ExternalGeom& ext : sk.external)
    held.insert(ext.genIds.begin(), ext.genIds.end());
  for (const DerivedOp& op : sk.derived)
    if (op.kind == DerivedKind::LinkedCopy)
      for (const auto& in : op.instances)
        held.insert(in.genId);
  const auto uvOf = [&](const PointRef& r) -> std::optional<glm::dvec2> {
    if (IsDatum(r.entity))
      return DatumPointUV(r.entity, r.which);
    const size_t i = sk.IndexOfEntity(r.entity);
    if (i == SIZE_MAX)
      return std::nullopt;
    return EntityPointUV(sk.entities[i], r.which);
  };
  const auto pinnedRef = [&](const PointRef& r) {
    return IsDatum(r.entity) || held.count(r.entity) != 0;
  };
  // The points the sketch pins: a Fixed point, a point coincident with the
  // origin or a datum, or with projected / linked geometry.
  std::vector<glm::dvec2> pinned;
  const auto pin = [&](std::optional<glm::dvec2> p) {
    if (!p)
      return;
    for (const glm::dvec2& q : pinned)
      if (glm::length(*p - q) < 1e-9 * (1.0 + glm::length(q)))
        return;
    pinned.push_back(*p);
  };
  bool onAxisX = false, onAxisY = false;
  for (const Constraint& c : sk.constraints) {
    if (c.kind == K::Fixed)
      pin(uvOf(c.a));
    else if (c.kind == K::Coincident && (pinnedRef(c.a) || pinnedRef(c.b)))
      pin(uvOf(pinnedRef(c.a) ? c.a : c.b));
    else if (c.kind == K::PointOnLine) {
      onAxisX |= c.b.entity == kAxisX;
      onAxisY |= c.b.entity == kAxisY;
    }
  }
  if (pinned.size() >= 2) {
    out.why = "not rescaled to the first dimension: " +
              std::to_string(pinned.size()) +
              " points are pinned, so no one scale keeps them all";
    return out;
  }

  glm::dvec2 anchor(0.0);
  if (pinned.size() == 1) {
    anchor = pinned[0];
  } else {
    // The centre of what was drawn; on a datum axis when the drawing has a
    // point held on it, so the scale keeps it there.
    glm::dvec2 lo(INFINITY), hi(-INFINITY);
    const auto grow = [&](bool constructionToo) {
      for (const Entity& e : sk.entities) {
        if (held.count(EntityId(e)) || (!constructionToo && IsConstruction(e)))
          continue;
        if (const auto* pt = std::get_if<Point>(&e)) {
          lo = glm::min(lo, pt->p);
          hi = glm::max(hi, pt->p);
        }
        for (const auto& poly : TessellateEntityPolylines(e))
          for (const glm::dvec2& q : poly) {
            lo = glm::min(lo, q);
            hi = glm::max(hi, q);
          }
      }
    };
    grow(false);
    if (!(lo.x <= hi.x))
      grow(true);
    if (!(lo.x <= hi.x))
      return out;
    anchor = 0.5 * (lo + hi);
    if (onAxisX)
      anchor.y = 0.0;
    if (onAxisY)
      anchor.x = 0.0;
  }

  for (Entity& e : sk.entities) {
    const uint32_t id = EntityId(e);
    if (held.count(id))
      continue;
    e = ScaleEntity(e, anchor, factor);
    SetEntityId(e, id);
  }
  for (Constraint& c : sk.constraints)
    if (IsDimension(c.kind))
      c.labelOffset *= factor;
  out.scaled = true;
  out.factor = factor;
  out.anchor = anchor;
  return out;
}

} // namespace sketch
