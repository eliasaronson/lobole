// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/HolePatternFeature.h"

#include "cad/CADKernel.h"
#include "core/AssemblySolve.h"
#include "core/DatumFrame.h"
#include "core/ElementHistory.h"
#include "core/features/SketchFeature.h"
#include "core/parts/FastenerTable.h"

#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <variant>

HolePatternFeature::HolePatternFeature(const std::string& name) {
  m_name = name;
}

namespace {

// What a face is, for a refusal that names it: "cylindrical", "a B-spline
// surface", ...
std::string SurfaceKind(const CADShape& shape, int faceIndex) {
  int i = 0;
  for (TopExp_Explorer exp(shape.GetShape(), TopAbs_FACE); exp.More();
       exp.Next(), i++) {
    if (i != faceIndex)
      continue;
    switch (BRepAdaptor_Surface(TopoDS::Face(exp.Current())).GetType()) {
    case GeomAbs_Plane:
      return "flat";
    case GeomAbs_Cylinder:
      return "cylindrical";
    case GeomAbs_Cone:
      return "conical";
    case GeomAbs_Sphere:
      return "spherical";
    case GeomAbs_Torus:
      return "toroidal";
    case GeomAbs_BSplineSurface:
    case GeomAbs_BezierSurface:
      return "a free-form surface";
    case GeomAbs_SurfaceOfRevolution:
      return "a surface of revolution";
    case GeomAbs_SurfaceOfExtrusion:
      return "an extruded surface";
    default:
      return "not a plane";
    }
  }
  return "not a face";
}

std::string Mm(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.4g mm", v);
  return buf;
}

} // namespace

std::string HolePatternFeature::WhyIncomplete() const {
  if (!face.IsSet() && frameId == 0)
    return "pick the flat face the pattern stands on, or a Frame";
  if (copy) {
    if (sourcePart == 0 && snapshot.empty())
      return "name the pattern it copies: source {part, pattern}";
    return {};
  }
  if (sketchId == 0 && points.empty())
    return "give the hole centres: a sketch on the anchor (sketch_id) or "
           "points_mm";
  return {};
}

bool HolePatternFeature::Execute(RegenContext& ctx) {
  m_holes.clear();
  m_joint = glm::dmat4(1.0);
  m_anchor = glm::dmat4(1.0);
  if (face.IsSet() && frameId != 0) {
    SetError("a hole pattern stands on ONE anchor: a face or a frame, not "
             "both");
    return false;
  }
  if (copy && (sketchId != 0 || !points.empty())) {
    SetError("a copy takes its holes from its source; sketch_id and "
             "points_mm are refused beside it");
    return false;
  }
  if (!copy && facing) {
    SetError("facing says how a copy meets its source; this pattern is no "
             "copy");
    return false;
  }
  if (copy && face.IsSet() && facing == Facing::Same) {
    SetError("a copy on a face meets its source face to face: facing is "
             "opposed on a face anchor (same is for a Frame both parts "
             "carry)");
    return false;
  }
  if (copy && frameId != 0 && !facing) {
    SetError("a copy on a Frame says how it meets its source: facing is "
             "opposed (the Frame's Z points out of this part) or same (both "
             "parts carry the same Frame)");
    return false;
  }
  if (sketchId != 0 && !points.empty()) {
    SetError("a hole pattern's centres are a sketch (sketch_id) or points_mm, "
             "not both");
    return false;
  }

  // The anchor's frame.
  if (face.IsSet()) {
    const Body* on = nullptr;
    std::optional<int> idx;
    uint64_t splitBy = 0;
    for (const Body& b : ctx.bodies) {
      if (b.createdBy != face.featureId)
        continue;
      if (auto i = assembly::FollowedFace(b.elementMap, face.name, &splitBy)) {
        on = &b;
        idx = i;
        break;
      }
    }
    if (on == nullptr) {
      std::string why = topo::UnresolvedReason(
          ctx, face, topo::ElementKind::Face, "anchor face");
      if (splitBy != 0)
        why += ". A face a later feature splits is no one face to stand on: "
               "anchor the pattern on a Frame instead";
      SetError(why);
      return false;
    }
    if (std::string why = MeshBodyRefusal(*on, "a hole pattern's anchor");
        !why.empty()) {
      SetError(why + "; anchor the pattern on a Frame or a DatumPlane fitted "
                     "to it");
      return false;
    }
    bool planar = false;
    const auto f = datumframe::JointFaceFrame(on->shape, *idx, &planar);
    if (!f || !planar) {
      SetError("anchor face '" + face.name + "' is " +
               SurfaceKind(on->shape, *idx) +
               "; a hole pattern stands on a flat face, or on a Frame (on a "
               "curved face, a Frame square to it)");
      return false;
    }
    m_anchor = *f;
  } else if (frameId != 0) {
    const Feature* fr = ctx.FindById(frameId);
    if (fr == nullptr || !datumframe::IsAnchor(*fr)) {
      std::string anchors;
      for (size_t i = 0; i < ctx.currentIndex && i < ctx.features.size(); i++) {
        const Feature& g = *ctx.features[i];
        if (!datumframe::IsAnchor(g))
          continue;
        anchors += (anchors.empty() ? "" : ", ") + std::to_string(g.GetId()) +
                   " (" + g.GetName() + ", " + datumframe::KindLabel(g) + ")";
      }
      SetError(
          (fr == nullptr
               ? "frame " + std::to_string(frameId) +
                     [&]() -> std::string {
                       const std::string w =
                           datumframe::WhyNotPublished(ctx, frameId);
                       return w.empty() ? " is gone or suppressed"
                                        : " is not published: " + w;
                     }()
               : "'" + fr->GetName() + "' is a " + fr->TypeName() +
                     ", not a Frame, DatumPlane or DatumAxis") +
          "; the frames before this pattern: " +
          (anchors.empty() ? std::string("none") : anchors));
      return false;
    }
    if (!fr->GetError().empty()) {
      SetError(std::string(datumframe::KindLabel(*fr)) + " '" + fr->GetName() +
               "' did not resolve: " + fr->GetError());
      return false;
    }
    m_anchor = datumframe::Matrix(*fr);
  } else {
    SetError("a hole pattern stands on a flat face {face: {feature_id, "
             "element}} or a Frame {frame: id}, and has neither");
    return false;
  }
  if (!std::isfinite(origin[0]) || !std::isfinite(origin[1]) ||
      !std::isfinite(rotationDeg.value)) {
    SetError("origin_mm and rotation_deg must be finite numbers");
    return false;
  }
  {
    const double a = glm::radians(rotationDeg.value);
    glm::dmat4 move(1.0);
    move[0] = glm::dvec4(std::cos(a), std::sin(a), 0.0, 0.0);
    move[1] = glm::dvec4(-std::sin(a), std::cos(a), 0.0, 0.0);
    move[3] = glm::dvec4(origin[0], origin[1], 0.0, 1.0);
    m_joint = m_anchor * move;
    // Both parts carry one Frame: this part's joint frame is it turned over
    // about its X, so it points out of this part as every joint frame does.
    if (copy && facing == Facing::Same) {
      glm::dmat4 flip(1.0);
      flip[1][1] = -1.0;
      flip[2][2] = -1.0;
      m_joint = m_joint * flip;
    }
  }

  // The layout, in the joint frame.
  std::vector<PatternHole> holes;
  if (copy) {
    // The snapshot is in the source's joint frame, which faces this one:
    // its v is this frame's -v
    // (docs/modeling/holes-and-threads.md#a-copy-from-another-part).
    if (snapshot.empty()) {
      SetError("this copy holds no holes: its source '" + sourceName +
               "' has not been taken (update_derived takes it)");
      return false;
    }
    for (const SnapshotHole& h : snapshot) {
      if (!std::isfinite(h.uv.x) || !std::isfinite(h.uv.y)) {
        SetError("snapshot hole " + std::to_string(h.id) +
                 " is not a finite point");
        return false;
      }
      holes.push_back({h.id, {h.uv.x, -h.uv.y}, {}});
    }
  } else if (sketchId != 0) {
    const auto* sk = dynamic_cast<const SketchFeature*>(ctx.FindById(sketchId));
    if (sk == nullptr) {
      SetError("the pattern's sketch (feature " + std::to_string(sketchId) +
               ") is not a sketch before it, or is suppressed");
      return false;
    }
    if (!sk->GetError().empty()) {
      SetError("the pattern's sketch '" + sk->GetName() +
               "' failed: " + sk->GetError());
      return false;
    }
    // A sketch ON the anchor: its plane is the anchor's plane. Its centres
    // are read in the anchor's frame and move with origin_mm and
    // rotation_deg, as points_mm do.
    const glm::dvec3 z(m_anchor[2]);
    const glm::dvec3 o(m_anchor[3]);
    const double c =
        std::abs(glm::dot(glm::normalize(sk->plane.GetNormal()), z));
    if (c < 1.0 - 1e-9) {
      char buf[48];
      std::snprintf(buf, sizeof buf, "%.3g",
                    glm::degrees(std::acos(std::clamp(c, -1.0, 1.0))));
      SetError("sketch '" + sk->GetName() +
               "' is not on the pattern's anchor: "
               "its plane is at " +
               buf +
               " degrees to it. Draw the centres on the anchor, or give "
               "points_mm");
      return false;
    }
    const double gap = glm::dot(sk->plane.GetOrigin() - o, z);
    if (std::abs(gap) > 1e-6 * std::max(1.0, glm::length(o))) {
      SetError("sketch '" + sk->GetName() +
               "' is not on the pattern's anchor: its plane is " +
               Mm(std::abs(gap)) +
               " from it. Draw the centres on the anchor, or give points_mm");
      return false;
    }
    const glm::dvec3 x(m_anchor[0]), y(m_anchor[1]);
    const auto add = [&](const glm::dvec2& uv, uint32_t id) {
      const glm::dvec3 w = sk->plane.PlaneToWorld(uv);
      holes.push_back({id, {glm::dot(w - o, x), glm::dot(w - o, y)}, {}});
    };
    for (const auto& e : sk->entities) {
      if (const auto* p = std::get_if<sketch::Point>(&e))
        add(p->p, p->id);
      else if (const auto* ci = std::get_if<sketch::Circle>(&e))
        add(ci->center, ci->id);
      else if (const auto* a = std::get_if<sketch::Arc>(&e))
        add(a->center, a->id);
    }
    if (holes.empty()) {
      SetError("sketch '" + sk->GetName() +
               "' has no points, circles or arcs: no hole centres");
      return false;
    }
  } else {
    if (pointExprs.size() != points.size())
      pointExprs.resize(points.size());
    for (size_t i = 0; i < points.size(); i++) {
      if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y)) {
        SetError("points_mm[" + std::to_string(i) + "] is not a finite point");
        return false;
      }
      holes.push_back({static_cast<uint32_t>(i), points[i], {}});
    }
    if (holes.empty()) {
      SetError("points_mm is empty: a pattern has at least one hole");
      return false;
    }
  }
  // Two holes on one centre are one hole named twice: which id a copy or a
  // mate pairs with would be a guess.
  for (size_t i = 0; i < holes.size(); i++)
    for (size_t j = i + 1; j < holes.size(); j++)
      if (glm::length(holes[i].uv - holes[j].uv) < 1e-6) {
        SetError("holes " + std::to_string(holes[i].id) + " and " +
                 std::to_string(holes[j].id) +
                 " are on the same centre: give each hole once");
        return false;
      }

  if (!thread.empty()) {
    std::string why;
    if (!parts::HoleDiameter(thread, parts::Fit::Normal, 0.0, &why)) {
      SetError("thread \"" + thread + "\": " + why);
      return false;
    }
  }
  for (PatternHole& h : holes)
    h.position = glm::dvec3(m_joint * glm::dvec4(h.uv, 0.0, 1.0));
  m_holes = std::move(holes);
  return true;
}
