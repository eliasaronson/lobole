// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/RouteSolve.h"

#include "core/Angles.h"
#include "core/BentPath.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/features/FrameFeature.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

namespace route {

namespace {

std::atomic<uint64_t> g_builds{0};

std::string Fmt(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4g", v);
  return buf;
}

std::string NodeLabel(const RouteNode& n) {
  return n.name.empty()
             ? "node " + std::to_string(n.id)
             : "'" + n.name + "' (node " + std::to_string(n.id) + ")";
}

// The part document a connector's path ends at (the part whose frame a stop
// names), or null.
const Document* LeafPart(const AssemblyDocument& asmDoc, const Connector& c,
                         const assembly::PartResolver& parts,
                         const assembly::AssemblyResolver& assemblies) {
  const Occurrence* o = asmDoc.FindById(c.occurrenceId);
  for (const uint64_t id : c.innerPath) {
    if (o == nullptr || o->refKind != OccurrenceRef::Assembly || !assemblies)
      return nullptr;
    const AssemblyDocument* sub = assemblies(o->partId);
    o = sub != nullptr ? sub->FindById(id) : nullptr;
  }
  if (o == nullptr || o->refKind != OccurrenceRef::Part || !parts)
    return nullptr;
  return parts(o->partId, o->configurationId);
}

void HashVec(inputhash::Hasher& h, const glm::dvec3& v) {
  h.F64(v.x);
  h.F64(v.y);
  h.F64(v.z);
}

// The distance from `p` to the segment a-b, and the parameter of the
// nearest point.
double SegmentDistance(const glm::dvec3& p, const glm::dvec3& a,
                       const glm::dvec3& b) {
  const glm::dvec3 d = b - a;
  const double l2 = glm::dot(d, d);
  const double t =
      l2 > 0.0 ? std::clamp(glm::dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return glm::length(p - (a + d * t));
}

} // namespace

std::optional<Section> ResolveSection(const Route& r,
                                      const std::vector<RouteType>& project,
                                      std::string* why) {
  const auto fail = [&](const std::string& s) -> std::optional<Section> {
    if (why)
      *why = s;
    return std::nullopt;
  };
  Section s;
  if (!r.type.empty()) {
    const RouteType* t = FindType(project, r.type);
    if (t == nullptr)
      return fail("no route type '" + r.type +
                  "' in the library; the nearest are: " +
                  NearTypeNames(project, r.type) + " (list_route_types)");
    if (t->kind != r.kind)
      return fail("route type '" + t->name + "' is a " + KindName(t->kind) +
                  ", and this route is a " + KindName(r.kind));
    s.type = t->name;
    s.odMm = t->odMm;
    s.wallMm = t->wallMm;
    s.minBendRatio = t->minBendRatio;
    s.minBendRadiusMm = t->minBendRadiusMm
                            ? *t->minBendRadiusMm
                            : t->minBendRatio.value_or(0.0) * t->odMm;
    s.formerRadiusMm = t->formerRadiusMm.value_or(s.minBendRadiusMm);
    s.kgPerM = t->kgPerM;
    s.material = t->material;
    s.colour = t->colour;
    return s;
  }
  const RouteSectionSpec& c = r.section;
  if (!(c.odMm > 0.0))
    return fail("a route names a `type` from the library, or states its "
                "section in full: `od_mm`, `wall_mm` and `min_bend_radius_mm` "
                "or `min_bend_ratio`");
  if (c.minBendRadiusMm.has_value() == c.minBendRatio.has_value())
    return fail("a custom section states its minimum bend as ONE of "
                "`min_bend_radius_mm` or `min_bend_ratio`: nothing assumes "
                "one for it");
  s.odMm = c.odMm;
  s.wallMm = c.wallMm;
  s.minBendRatio = c.minBendRatio;
  s.minBendRadiusMm =
      c.minBendRadiusMm ? *c.minBendRadiusMm : *c.minBendRatio * c.odMm;
  s.formerRadiusMm = c.formerRadiusMm.value_or(s.minBendRadiusMm);
  s.kgPerM = c.kgPerM;
  s.material = c.material;
  return s;
}

std::string ShapeRefusal(const Route& r) {
  if (r.kind != RouteKind::Rigid)
    return std::string("a ") + KindName(r.kind) +
           " route is solved as a smooth curve, and the flexible solve "
           "arrives in R2 (docs/plans/routing.md); a rigid line routes now";
  if (r.nodes.size() < 2)
    return "a route runs between at least two nodes: a stop {stop: "
           "{occurrence, frame}} or a via point {via: {occurrence, "
           "point_mm}} at each end";
  for (size_t i = 0; i < r.nodes.size(); i++)
    for (size_t j = i + 1; j < r.nodes.size(); j++)
      if (r.nodes[i].id == r.nodes[j].id)
        return "two nodes share id " + std::to_string(r.nodes[i].id);
  if (!r.type.empty() && r.section.odMm > 0.0)
    return "a route names a `type` OR states its section in full, not both: "
           "the type is the catalogue entry its numbers come from";
  if (r.type.empty() && !(r.section.odMm > 0.0))
    return "a route names a `type` from the library (list_route_types), or "
           "states its section in full (`od_mm`, `wall_mm`, "
           "`min_bend_radius_mm` or `min_bend_ratio`)";
  if (r.type.empty() && r.kind != RouteKind::Cable &&
      !(r.section.wallMm > 0.0 && r.section.wallMm < r.section.odMm / 2.0))
    return std::string("a ") + KindName(r.kind) +
           " needs `wall_mm`, above 0 and under half its diameter";
  if (r.section.formerRadiusMm && r.kind != RouteKind::Rigid)
    return "only a rigid line is bent on a former (`former_radius_mm`)";
  return {};
}

Resolution Resolve(const AssemblyDocument& asmDoc, const Route& r,
                   const Section& section, const assembly::PartResolver& parts,
                   const assembly::AssemblyResolver& assemblies) {
  Resolution out;
  inputhash::Hasher h;
  h.U64(static_cast<uint64_t>(r.kind));
  h.Str(section.type);
  for (const double v : {section.odMm, section.wallMm, section.minBendRadiusMm,
                         section.formerRadiusMm, section.kgPerM.value_or(-1.0)})
    h.F64(v);
  h.Str(section.material);
  h.Str(section.colour);
  h.Str(r.name);
  for (const RouteNode& n : r.nodes) {
    ResolvedNode rn;
    rn.id = n.id;
    rn.label = NodeLabel(n);
    rn.stop = n.kind == RouteNodeKind::Stop;
    const Occurrence* occ = asmDoc.FindById(n.at.occurrenceId);
    if (occ == nullptr) {
      out.error = (rn.stop ? "stop " : "via point ") + rn.label +
                  ": occurrence " + std::to_string(n.at.occurrenceId) +
                  " is gone";
      return out;
    }
    if (asmDoc.OccurrenceSuppressed(occ->id) || !occ->visible) {
      out.error = (rn.stop ? "stop " : "via point ") + rn.label + " is on '" +
                  occ->name +
                  "', which the active configuration suppresses or which is "
                  "hidden: the run has nothing to pass through there";
      return out;
    }
    if (rn.stop) {
      std::string why;
      const auto local =
          assembly::ConnectorLocalFrame(n.at, asmDoc, parts, &why, assemblies);
      if (!local) {
        out.error = "stop " + rn.label + " on '" + occ->name +
                    "' does not resolve" + (why.empty() ? "" : ": " + why);
        return out;
      }
      const glm::dmat4 world = occ->Rigid() * *local;
      rn.at = glm::dvec3(world[3]);
      rn.z = glm::normalize(glm::dvec3(world[2]));
      if (const Document* part = LeafPart(asmDoc, n.at, parts, assemblies))
        if (const auto* fr = dynamic_cast<const FrameFeature*>(
                part->FindFeatureById(n.at.anchor.frameId));
            fr != nullptr && fr->route) {
          rn.boreMm = fr->route->boreMm.value;
          if (fr->route->stubMm)
            rn.stubMm = fr->route->stubMm->value;
        }
    } else {
      std::string path = std::to_string(occ->id);
      for (const uint64_t id : n.at.innerPath)
        path += "/" + std::to_string(id);
      const auto hit = assembly::ResolvePath(asmDoc, path, parts, assemblies);
      if (!hit) {
        out.error =
            "via point " + rn.label + " does not resolve: " + hit.error();
        return out;
      }
      // On the opposite hand the part's coordinates are reflected about its
      // own XZ plane (Document::Mirrored), and the placement is proper.
      glm::dvec3 p = n.pointMm;
      if (hit->mirrored)
        p.y = -p.y;
      rn.at = glm::dvec3(hit->world * glm::dvec4(p, 1.0));
    }
    h.U64(rn.id);
    h.U64(rn.stop ? 1 : 0);
    HashVec(h, rn.at);
    HashVec(h, rn.z);
    h.F64(rn.boreMm.value_or(-1.0));
    h.F64(rn.stubMm.value_or(-1.0));
    out.nodes.push_back(std::move(rn));
  }
  out.key = h.Digest();
  return out;
}

std::shared_ptr<const Solved> Build(const Route& r, const Section& section,
                                    const Resolution& res, std::string* why) {
  g_builds++;
  auto solved = std::make_shared<Solved>();
  solved->section = section;
  const auto& nodes = res.nodes;
  if (nodes.size() < 2) {
    if (why)
      *why = "a route runs between at least two nodes";
    return nullptr;
  }
  for (size_t i = 0; i < nodes.size(); i++) {
    SolvedNode sn;
    sn.id = nodes[i].id;
    sn.at = nodes[i].at;
    if (nodes[i].stop)
      sn.z = nodes[i].z;
    sn.clip = nodes[i].stop && i > 0 && i + 1 < nodes.size();
    solved->nodes.push_back(sn);
  }

  // RIGID: line-arc-line on the former. The corners are the ends, the stubs'
  // ends and the via points; a clip does not drive the path, it is checked
  // to sit on a straight (clip_off_straight below).
  const double R = section.formerRadiusMm;
  // A stop at an end keeps `stub` of straight out of its frame before the
  // bend begins, so its corner stands stub + the bend's tangent out along
  // its Z: found by a few passes, the turn depending on where the corner is.
  struct End {
    bool stop = false;
    glm::dvec3 o{0.0}, z{0.0};
    double stub = 0.0;
  };
  // The run leaves a port along its +Z, and arrives at the far one along
  // its -Z: either way the corner stands out along +Z.
  const auto endOf = [&](const ResolvedNode& n) {
    End e;
    e.stop = n.stop;
    e.o = n.at;
    e.z = n.z;
    e.stub = n.stubMm.value_or(1.5 * section.odMm);
    return e;
  };
  const End a = endOf(nodes.front()), b = endOf(nodes.back());
  std::vector<glm::dvec3> vias;
  for (size_t i = 1; i + 1 < nodes.size(); i++)
    if (!nodes[i].stop)
      vias.push_back(nodes[i].at);
  double ta = 0.0, tb = 0.0;
  std::vector<glm::dvec3> pts;
  const auto assemble = [&](bool final) {
    pts.clear();
    pts.push_back(a.o);
    if (a.stop)
      pts.push_back(a.o + a.z * (a.stub + ta));
    pts.insert(pts.end(), vias.begin(), vias.end());
    if (b.stop)
      pts.push_back(b.o + b.z * (b.stub + tb));
    pts.push_back(b.o);
    // a stub corner on its origin (stub 0 and no turn) is no corner
    if (final)
      pts.erase(std::unique(pts.begin(), pts.end(),
                            [](const glm::dvec3& p, const glm::dvec3& q) {
                              return glm::length(p - q) < 1e-9;
                            }),
                pts.end());
  };
  // The tangent length of the bend at corner i. At an end's stub corner the
  // run comes out of the frame along its Z (into the far one along -Z):
  // that, not the difference of two points, is the turn's incoming (or
  // outgoing) direction -- with a stub of 0 the corner starts ON the origin,
  // and a zero-length difference read as no bend lost the first leg.
  const auto tangentAt = [&](size_t i) {
    if (i == 0 || i + 1 >= pts.size())
      return 0.0;
    glm::dvec3 u = pts[i] - pts[i - 1], v = pts[i + 1] - pts[i];
    if (a.stop && i == 1)
      u = a.z;
    if (b.stop && i + 2 == pts.size())
      v = -b.z;
    if (glm::length(u) < 1e-9 || glm::length(v) < 1e-9)
      return 0.0;
    const double turn =
        std::atan2(glm::length(glm::cross(u, v)), glm::dot(u, v));
    return turn < M_PI - 1e-3 ? R * std::tan(turn / 2.0) : 0.0;
  };
  for (int pass = 0; pass < 12; pass++) {
    assemble(false);
    const double na = a.stop ? tangentAt(1) : 0.0;
    const double nb = b.stop ? tangentAt(pts.size() - 2) : 0.0;
    const bool done = std::abs(na - ta) < 1e-9 && std::abs(nb - tb) < 1e-9;
    ta = na;
    tb = nb;
    if (done)
      break;
  }
  assemble(true);
  std::string bendWhy;
  const auto plan = bentpath::Build(pts, R, &bendWhy);
  if (!plan) {
    if (why)
      *why = "the line cannot be bent on its " + Fmt(R) +
             " mm former: " + bendWhy +
             " (the points are the ends, each stop's stub end and "
             "the via points, in order)";
    return nullptr;
  }
  solved->corners = pts;
  solved->formerRadiusMm = R;
  solved->lengthMm = plan->length;
  solved->minRadiusMm = plan->bends.empty() ? 0.0 : R;
  for (const bentpath::Bend& bd : plan->bends)
    solved->bends.push_back({bd.angleDeg, bd.straightBefore, bd.rollDeg});

  // bend_radius: the former against the tube's minimum.
  {
    Check c;
    c.name = "bend_radius";
    c.limit = section.minBendRadiusMm;
    if (plan->bends.empty()) {
      c.status = "pass";
      c.note = "a straight run: no bend";
    } else {
      c.value = R;
      c.where = plan->bends.front().corner;
      c.status = R + 1e-9 >= section.minBendRadiusMm ? "pass" : "fail";
      c.note = "bent on a " + Fmt(R) +
               " mm former; the tube bends no "
               "tighter than " +
               Fmt(section.minBendRadiusMm) + " mm";
    }
    solved->checks.push_back(c);
  }
  // fit: each stop's bore against the run's diameter.
  for (const ResolvedNode& n : nodes) {
    if (!n.stop)
      continue;
    Check c;
    c.name = "fit";
    c.node = n.id;
    c.where = n.at;
    c.value = section.odMm;
    if (!n.boreMm) {
      c.status = "unchecked";
      c.note = "stop " + n.label +
               "'s frame has no route bore (a Frame's "
               "`route: {bore_mm}`), so its fit is unchecked";
    } else {
      c.limit = *n.boreMm;
      c.status = section.odMm <= *n.boreMm + 1e-9 ? "pass" : "fail";
      c.note = "the run's " + Fmt(section.odMm) + " mm through stop " +
               n.label + "'s " + Fmt(*n.boreMm) + " mm bore";
    }
    solved->checks.push_back(c);
  }
  // clip_off_straight: a clip on a hard line sits on a straight, its axis
  // along it.
  const double posTol = 0.05 * section.odMm, angTolDeg = 1.0;
  for (size_t i = 1; i + 1 < nodes.size(); i++) {
    if (!nodes[i].stop)
      continue;
    const ResolvedNode& n = nodes[i];
    double best = 1e300;
    const bentpath::Piece* on = nullptr;
    for (const bentpath::Piece& pc : plan->pieces) {
      if (pc.arc)
        continue;
      const double d = SegmentDistance(n.at, pc.a, pc.b);
      if (d < best) {
        best = d;
        on = &pc;
      }
    }
    Check c;
    c.name = "clip_off_straight";
    c.node = n.id;
    c.where = n.at;
    c.limit = posTol;
    if (on == nullptr) {
      c.status = "fail";
      c.note = "clip " + n.label + ": the line has no straight to sit on";
    } else {
      const glm::dvec3 dir = glm::normalize(on->b - on->a);
      const double angDeg = angles::ToDegrees(
          std::acos(std::clamp(std::abs(glm::dot(dir, n.z)), 0.0, 1.0)));
      c.value = best;
      if (best > posTol) {
        c.status = "fail";
        c.note = "clip " + n.label + " is " + Fmt(best) +
                 " mm off the nearest straight (within " + Fmt(posTol) +
                 " mm, 5% of the diameter, passes): move a via point so a "
                 "straight runs through it";
      } else if (angDeg > angTolDeg) {
        c.status = "fail";
        c.note = "clip " + n.label + "'s axis is " + Fmt(angDeg) +
                 " degrees off the straight through it (within 1 passes)";
      } else {
        c.status = "pass";
        c.note = "clip " + n.label + " on a straight";
      }
    }
    solved->checks.push_back(c);
  }
  return solved;
}

uint64_t BuildCount() { return g_builds.load(); }

} // namespace route
