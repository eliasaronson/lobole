// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblyCut.h"

#include "cad/SketchPlane.h"
#include "core/BodyMode.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/features/BooleanFeature.h" // BooleanOp
#include "core/sketch/SketchProfile.h"

#include <algorithm>
#include <cmath>

namespace assemblycut {

const char* KindName(AssemblyCutKind k) {
  return k == AssemblyCutKind::Hole ? "hole" : "extrude";
}

bool KindFromName(const std::string& name, AssemblyCutKind& out) {
  if (name == "extrude")
    out = AssemblyCutKind::Extrude;
  else if (name == "hole")
    out = AssemblyCutKind::Hole;
  else
    return false;
  return true;
}

namespace {

bool Finite(const glm::dvec3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool Finite(const glm::dvec2& v) {
  return std::isfinite(v.x) && std::isfinite(v.y);
}

} // namespace

std::string Refusal(const AssemblyCut& cut) {
  const opening::Plane& p = cut.plane;
  if (!Finite(p.origin) || !Finite(p.normal) || !Finite(p.xDir))
    return "the cut's plane must hold finite numbers";
  if (std::abs(glm::length(p.normal) - 1.0) > 1e-6 ||
      std::abs(glm::length(p.xDir) - 1.0) > 1e-6)
    return "the cut's plane needs a unit normal and a unit x direction";
  if (std::abs(glm::dot(p.normal, p.xDir)) > 1e-6)
    return "the cut's x direction must lie in its plane (square to the "
           "normal)";
  if (!cut.throughAll && !(cut.depthMm > 0.0 && std::isfinite(cut.depthMm)))
    return "depth_mm must be a positive number of millimetres (or cut "
           "through_all)";
  if (!cut.throughAll && cut.bothSides)
    return "both_sides goes with through_all: a blind cut goes depth_mm "
           "into the material from its plane";
  if (cut.kind == AssemblyCutKind::Hole) {
    if (cut.points.empty())
      return "a hole is drilled at one or more points: give points_mm";
    for (const glm::dvec2& q : cut.points)
      if (!Finite(q))
        return "a hole's points must hold finite numbers";
    if (!(cut.holeDiameterMm > 0.0 && std::isfinite(cut.holeDiameterMm)))
      return "a hole states its size: diameter_mm, or a fit {thread, kind} "
             "it is drilled for";
    if (!cut.profile.empty())
      return "a hole is drilled at points; an outline is an extrude's";
    return {};
  }
  if (!cut.points.empty() || cut.holeDiameterMm != 0.0 ||
      !cut.fitThread.empty())
    return "points, a diameter and a fit are a hole's; an extrude cuts its "
           "profile";
  if (cut.profile.empty())
    return "an extrude cut needs a profile: one or more closed outlines";
  for (const opening::Loop& l : cut.profile) {
    if (l.circle) {
      if (!Finite(l.center) || !(l.radius > 0.0 && std::isfinite(l.radius)))
        return "a circle in the profile needs a centre and a positive "
               "diameter";
      continue;
    }
    if (l.points.size() < 3)
      return "a polygon in the profile needs at least three points";
    for (const glm::dvec2& q : l.points)
      if (!Finite(q))
        return "the profile's points must hold finite numbers";
    double area = 0.0;
    for (size_t i = 0; i < l.points.size(); i++) {
      const glm::dvec2& a = l.points[i];
      const glm::dvec2& b = l.points[(i + 1) % l.points.size()];
      area += a.x * b.y - b.x * a.y;
    }
    if (std::abs(area) < 1e-9)
      return "a polygon in the profile encloses no area";
  }
  return {};
}

std::vector<opening::Loop> LoopsOf(const AssemblyCut& cut) {
  if (cut.kind == AssemblyCutKind::Extrude)
    return cut.profile;
  std::vector<opening::Loop> out;
  for (const glm::dvec2& q : cut.points) {
    opening::Loop l;
    l.circle = true;
    l.center = q;
    l.radius = 0.5 * cut.holeDiameterMm;
    out.push_back(l);
  }
  return out;
}

bool ToolIn(const AssemblyCut& cut, const glm::dmat4& planeToPart,
            const glm::dvec3& lo, const glm::dvec3& hi, Tool& out) {
  const glm::dvec3 origin =
      glm::dvec3(planeToPart * glm::dvec4(cut.plane.origin, 1.0));
  const glm::dvec3 n = glm::normalize(
      glm::dvec3(planeToPart * glm::dvec4(cut.plane.normal, 0.0)));
  const glm::dvec3 x =
      glm::normalize(glm::dvec3(planeToPart * glm::dvec4(cut.plane.xDir, 0.0)));
  // How far the part reaches either side of the plane: the box's corners
  // along the normal.
  double above = -1e300, below = -1e300; // +normal, -normal
  for (int i = 0; i < 8; i++) {
    const glm::dvec3 c((i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y,
                       (i & 4) ? hi.z : lo.z);
    const double d = glm::dot(c - origin, n);
    above = std::max(above, d);
    below = std::max(below, -d);
  }
  const double diag = glm::length(hi - lo);
  const double margin = std::max(1.0, 0.01 * diag);
  // Starts a hair outside the plane, so a cut drawn on a face does not
  // share it with the body (a coincident cap is what exact booleans get
  // wrong); the hair is far below anything a part is made to.
  const double hair = 1e-4;
  // A cut through all that takes the whole depth of the part starts a
  // margin past the part rather than at its plane, so two placements cut
  // alike are keyed alike wherever the plane stands above them (a hole
  // drilled down a stack is one cut copy for every plate it goes through).
  double start = hair, length = 0.0;
  if (!cut.throughAll) {
    length = cut.depthMm + hair;
  } else if (cut.bothSides) {
    start = above + margin;
    length = above + below + 2.0 * margin;
  } else {
    if (below <= 0.0)
      return false; // all of it on the side the cut does not go to
    if (above <= hair)
      start = above + margin; // all of it on the side the cut goes to
    length = start + below + margin;
  }
  if (!cut.throughAll && below <= 0.0)
    return false; // all of it on the side the cut does not go to
  out.plane.origin = origin + n * start;
  out.plane.normal = n;
  out.plane.xDir = x;
  out.lengthMm = length;
  out.pastPlaneMm = start - hair;
  out.loops = LoopsOf(cut);
  out.tag = (1ull << 62) | cut.id;
  return true;
}

uint64_t KeyOf(const std::vector<Tool>& tools) {
  inputhash::Hasher h;
  const auto q = [&](double v) {
    h.F64(std::round(v * 1e6) / 1e6 + 0.0); // + 0.0: -0 and 0 alike
  };
  const auto q3 = [&](const glm::dvec3& v) {
    q(v.x);
    q(v.y);
    q(v.z);
  };
  for (const Tool& t : tools) {
    h.U64(t.tag);
    q3(t.plane.normal);
    // The start plane's offset along the normal, and each outline where it
    // lies in the part: a circle by its centre and radius only.
    q(glm::dot(t.plane.origin, t.plane.normal));
    q(t.lengthMm);
    for (const opening::Loop& l : t.loops) {
      if (l.circle) {
        h.U64(1);
        q3(t.plane.From(l.center));
        q(l.radius);
      } else {
        h.U64(2);
        for (const glm::dvec2& p : l.points)
          q3(t.plane.From(p));
      }
    }
  }
  return h.Digest();
}

namespace {

std::vector<sketch::Loop> SketchLoops(const std::vector<opening::Loop>& in) {
  std::vector<sketch::Loop> loops;
  for (const opening::Loop& l : in) {
    sketch::Loop out;
    if (l.circle) {
      out.circle = sketch::Circle{l.center, l.radius};
    } else {
      for (size_t i = 0; i < l.points.size(); i++) {
        sketch::LoopEdge e;
        e.a = l.points[i];
        e.b = l.points[(i + 1) % l.points.size()];
        e.entityId = static_cast<uint32_t>(i + 1);
        out.edges.push_back(e);
      }
    }
    loops.push_back(std::move(out));
  }
  return loops;
}

} // namespace

Result Cut(const std::vector<Body>& bodies, const std::vector<Tool>& tools) {
  Result r;
  r.bodies = bodies;
  r.removedMm3.assign(tools.size(), 0.0);
  for (size_t ti = 0; ti < tools.size(); ti++) {
    const Tool& t = tools[ti];
    const SketchPlane plane(t.plane.origin, t.plane.normal, t.plane.xDir);
    ElementMap map;
    std::string why;
    const CADShape prism =
        sketch::BuildPrismNamed(plane, SketchLoops(t.loops), t.lengthMm,
                                /*reversed=*/true, t.tag, map, &why);
    if (!prism.IsValid()) {
      r.error =
          why.empty() ? "the cut's outline could not be made a solid" : why;
      r.bodies = bodies;
      r.removedMm3.assign(tools.size(), 0.0);
      return r;
    }
    glm::dvec3 tlo, thi;
    prism.GetBoundingBox(tlo, thi);
    for (Body& b : r.bodies) {
      if (b.reference || b.IsMesh() || !b.shape.IsValid())
        continue;
      glm::dvec3 lo, hi;
      b.shape.GetBoundingBox(lo, hi);
      if (glm::any(glm::lessThan(hi, tlo)) ||
          glm::any(glm::greaterThan(lo, thi)))
        continue; // the boxes do not meet: nothing to take
      const double before = b.shape.Volume();
      // BooleanNamed runs on copies of both operands, so the body this
      // shares with the part as designed is not written to.
      CheckedBoolean res =
          CheckedBooleanNamed("assembly cut", BooleanOp::Subtract, b.name,
                              b.shape, b.elementMap, prism, map, t.tag);
      if (!res.shape.IsValid()) {
        r.error = !res.error.empty()     ? res.error
                  : !res.refusal.empty() ? res.refusal
                                         : "the cut's boolean failed";
        r.bodies = bodies;
        r.removedMm3.assign(tools.size(), 0.0);
        return r;
      }
      const double after = res.shape.Volume();
      const double removed = before - after;
      // Less than a millionth of the body (or of a cubic micrometre) is
      // the boolean's noise, not a cut.
      if (removed <= std::max(1e-9, 1e-6 * before))
        continue;
      r.removedMm3[ti] += removed;
      b.shape = std::move(res.shape);
      b.elementMap = std::move(res.map);
    }
  }
  return r;
}

} // namespace assemblycut
