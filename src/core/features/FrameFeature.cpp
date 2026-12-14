// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/FrameFeature.h"

#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/FrameMath.h"
#include "core/Measure.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cmath>

namespace {

// Feature ids of the bodies present, for a refusal that names what exists.
std::string BodyProducers(const std::vector<Body>& bodies) {
  std::string s;
  size_t n = 0;
  for (const Body& b : bodies) {
    if (n++ == 8) {
      s += ", ...";
      break;
    }
    if (!s.empty())
      s += ", ";
    s += std::to_string(b.createdBy) + " (" + b.name + ")";
  }
  return s.empty() ? "none" : s;
}

// "12 (hp_a), 14 (hp_b)": the Frames among `features[0, end)`, for a
// refusal that names what a point could stand on.
std::string FramesAmong(const std::vector<std::unique_ptr<Feature>>& features,
                        size_t end) {
  std::string s;
  for (size_t i = 0; i < end && i < features.size(); i++)
    if (dynamic_cast<const FrameFeature*>(features[i].get()) != nullptr &&
        !features[i]->IsSuppressed()) {
      if (!s.empty())
        s += ", ";
      s += std::to_string(features[i]->GetId()) + " (" +
           features[i]->GetName() + ")";
    }
  return s.empty() ? std::string("none") : s;
}

std::string Coords(const glm::dvec3& p) {
  const auto num = [](double v) {
    std::string t = std::to_string(std::round(v * 1e4) / 1e4);
    t.erase(t.find_last_not_of('0') + 1);
    if (!t.empty() && t.back() == '.')
      t.pop_back();
    return t == "-0" ? std::string("0") : t;
  };
  return "(" + num(p.x) + ", " + num(p.y) + ", " + num(p.z) + ")";
}

} // namespace

bool frame::PointOnFrame(const RegenContext& ctx, uint64_t frameId,
                         glm::dvec3& out, std::string& why) {
  const Feature* f = ctx.FindById(frameId);
  const auto* fr = dynamic_cast<const FrameFeature*>(f);
  if (fr == nullptr) {
    // One a Template instance would publish says why it does not.
    const std::string unpublished =
        f == nullptr ? datumframe::WhyNotPublished(ctx, frameId) : "";
    why = "frame " + std::to_string(frameId) + " is " +
          (f != nullptr ? "a " + f->TypeName() + " ('" + f->GetName() + "')"
           : !unpublished.empty()
               ? "not published: " + unpublished
               : std::string("not an earlier Frame of this part")) +
          "; a point stands on an earlier Frame: " +
          FramesAmong(ctx.features, ctx.currentIndex);
    return false;
  }
  if (!fr->GetError().empty()) {
    why = "frame '" + fr->GetName() + "' did not resolve: " + fr->GetError();
    return false;
  }
  out = fr->Origin();
  return true;
}

bool frame::PointOnFrame(const Document& doc, const Feature& self,
                         uint64_t frameId, glm::dvec3& out, std::string& why) {
  const auto& features = doc.GetFeatures();
  size_t end = features.size();
  if (self.GetId() != 0)
    for (size_t i = 0; i < features.size(); i++)
      if (features[i]->GetId() == self.GetId()) {
        end = i;
        break;
      }
  size_t at = 0;
  const Feature* f = doc.FindFeatureById(frameId, &at);
  if (f == nullptr) {
    // A Frame a Template instance publishes stands where the instance does
    // (docs/modeling/templates.md#published-frames).
    f = datumframe::FindById(doc, frameId);
    if (const Feature* t = datumframe::Publisher(doc, frameId))
      (void)doc.FindFeatureById(t->GetId(), &at);
  }
  const auto* fr = dynamic_cast<const FrameFeature*>(f);
  if (fr == nullptr || at >= end || fr->IsSuppressed()) {
    std::string what;
    if (f == nullptr) {
      const std::string unpublished = datumframe::WhyNotPublished(doc, frameId);
      what = "frame " + std::to_string(frameId) +
             (unpublished.empty() ? " is no feature of this part"
                                  : " is not published: " + unpublished);
    } else if (fr == nullptr)
      what = "feature " + std::to_string(frameId) + " ('" + f->GetName() +
             "') is a " + f->TypeName() + ", not a Frame";
    else if (fr->IsSuppressed())
      what = "frame '" + fr->GetName() + "' is suppressed";
    else
      what = "frame '" + fr->GetName() + "' comes after this feature";
    why = what +
          "; a point stands on an earlier Frame: " + FramesAmong(features, end);
    return false;
  }
  if (!fr->GetError().empty()) {
    why = "frame '" + fr->GetName() + "' did not resolve: " + fr->GetError();
    return false;
  }
  out = fr->Origin();
  return true;
}

std::unique_ptr<Feature> frame::EvaluatedCopy(const Feature& f,
                                              const Document& doc) {
  std::unique_ptr<Feature> copy = f.Clone();
  copy->VisitExprs([&](const ExprSlot& slot) {
    (void)EvaluateSlot(slot, doc.Symbols()); // a failure is Execute's to say
  });
  return copy;
}

std::string frame::PointLabel(const std::string& role, uint64_t frameId,
                              const glm::dvec3& at, const Document* doc,
                              const RegenContext* ctx) {
  if (frameId == 0)
    return role + " " + Coords(at);
  const Feature* f = ctx != nullptr   ? ctx->FindById(frameId)
                     : doc != nullptr ? datumframe::FindById(*doc, frameId)
                                      : nullptr;
  return role + " (frame " +
         (f != nullptr ? "'" + f->GetName() + "'" : std::to_string(frameId)) +
         " at " + Coords(at) + ")";
}

std::string frame::WhyDegenerate(const std::vector<glm::dvec3>& points,
                                 const std::vector<std::string>& labels,
                                 bool collinear) {
  constexpr double kTol = 1e-6; // mm
  for (size_t i = 0; i < points.size(); i++)
    for (size_t k = i + 1; k < points.size(); k++)
      if (glm::length(points[k] - points[i]) < kTol)
        return labels[i] + " and " + labels[k] + " coincide";
  if (collinear && points.size() == 3) {
    // The third point's distance from the line through the first two.
    const glm::dvec3 d = glm::normalize(points[1] - points[0]);
    if (glm::length(glm::cross(d, points[2] - points[0])) < kTol)
      return labels[0] + ", " + labels[1] + " and " + labels[2] +
             " are on one line";
  }
  return {};
}

std::string FrameFeature::WhyRefusedOn(const std::vector<Body>& input,
                                       const Document& doc) const {
  (void)input;
  if (kind != FrameKind::Through)
    return {};
  const auto copy = frame::EvaluatedCopy(*this, doc);
  const auto& self = static_cast<const FrameFeature&>(*copy);
  std::vector<glm::dvec3> pts;
  std::vector<std::string> labels;
  const auto add = [&](const char* role, const DatumPoint& p) -> std::string {
    glm::dvec3 at = p.at;
    std::string why;
    if (p.frameId != 0 && !frame::PointOnFrame(doc, *this, p.frameId, at, why))
      return std::string(role) + ": " + why;
    pts.push_back(at);
    labels.push_back(frame::PointLabel(role, p.frameId, at, &doc));
    return {};
  };
  if (std::string why = add("origin", self.throughOrigin); !why.empty())
    return why;
  if (std::string why = add("toward", self.toward); !why.empty())
    return why;
  if (self.beside)
    if (std::string why = add("beside", *self.beside); !why.empty())
      return why;
  return frame::WhyDegenerate(pts, labels, /*collinear=*/true);
}

FrameFeature::FrameFeature(const std::string& name, FrameKind kind)
    : kind(kind) {
  m_name = name;
}

bool frame::ElementFrame(const std::vector<Body>& bodies, const ElementRef& ref,
                         glm::dvec3& origin, glm::dvec3& axis,
                         glm::dvec3& xHint, bool& circular, std::string& why) {
  circular = false;
  const Body* owner = nullptr;
  for (const Body& b : bodies) {
    if (b.createdBy != ref.featureId)
      continue;
    owner = &b;
    // A face name is tried before an edge name of the same spelling; the
    // two maps never share names in practice, but the order is explicit.
    if (const auto faceIdx = b.elementMap.Resolve(ref.name)) {
      glm::dvec3 o, primary, x;
      if (b.shape.FacePlane(*faceIdx, o, primary, x)) {
        origin = o;
        axis = primary;
        xHint = x;
        return true;
      }
      if (b.shape.FaceAxis(*faceIdx, o, primary, x)) {
        origin = o;
        axis = primary;
        xHint = x;
        circular = true;
        return true;
      }
      why = "face '" + ref.name +
            "' has no frame (planar, cylindrical, conical and spherical "
            "faces do)";
      return false;
    }
    if (const auto edgeIdx = b.elementMap.ResolveEdge(ref.name)) {
      const auto info = Measure::DescribeEdgeAt(b, *edgeIdx);
      glm::dvec3 p;
      if (!info || !info->hasAxis || !b.shape.EdgeSnapPoint(*edgeIdx, p)) {
        why = "edge '" + ref.name +
              "' is not circular — a frame needs a circle or arc (centre + "
              "axis); a line has no centre";
        return false;
      }
      origin = p;
      axis = info->axis;
      xHint = glm::dvec3(0.0); // Build picks a deterministic perpendicular
      circular = true;
      return true;
    }
  }
  if (owner == nullptr) {
    why = "no body created by feature " + std::to_string(ref.featureId) +
          "; bodies here are created by: " + BodyProducers(bodies);
    return false;
  }
  // Owner found, name gone: the usual cause is a later feature extending
  // the face's history name — offer the names that keep it as a prefix.
  std::string similar;
  for (const auto& [idx, name] : owner->elementMap.names) {
    (void)idx;
    if (name.size() > ref.name.size() &&
        name.compare(0, ref.name.size(), ref.name) == 0) {
      if (!similar.empty())
        similar += ", ";
      similar += name;
    }
  }
  why = "element '" + ref.name + "' not found on the body of feature " +
        std::to_string(ref.featureId) +
        (similar.empty() ? std::string(" (list_elements names what is there)")
                         : "; similar: " + similar);
  return false;
}

bool FrameFeature::Execute(RegenContext& ctx) {
  // What a failed evaluation leaves is the default, as on a fresh object
  // -- never the last good one, which a dependent would build on.
  m_frame = glm::dmat4(1.0);
  switch (kind) {
  case FrameKind::Explicit: {
    if (glm::dot(zAxis, zAxis) < 1e-12) {
      SetError("z_axis is zero");
      return false;
    }
    m_frame =
        frame::Build(glm::dvec3(origin[0], origin[1], origin[2]), xAxis, zAxis);
    return true;
  }
  case FrameKind::FromElement: {
    if (elements.empty()) {
      SetError("no element named — a frame from elements needs one face or "
               "edge, or several circular ones for a bolt circle");
      return false;
    }
    if (elements.size() == 1) {
      glm::dvec3 o, z, x;
      bool circular = false;
      std::string why;
      if (!frame::ElementFrame(ctx.bodies, elements[0], o, z, x, circular,
                               why)) {
        SetError(why);
        return false;
      }
      m_frame = frame::Build(o, x, flip ? -z : z);
      return true;
    }
    // A bolt circle: every element circular, axes parallel, origin at the
    // mean of the centres, X toward the first hole so the frame is oriented
    // by the pattern and not by an accident of the kernel.
    glm::dvec3 sum(0.0), z0(0.0), first(0.0);
    for (size_t i = 0; i < elements.size(); i++) {
      glm::dvec3 o, z, x;
      bool circular = false;
      std::string why;
      if (!frame::ElementFrame(ctx.bodies, elements[i], o, z, x, circular,
                               why)) {
        SetError(why);
        return false;
      }
      if (!circular) {
        SetError("element " + std::to_string(i + 1) + " ('" + elements[i].name +
                 "') is planar — a bolt circle is made of circular edges or "
                 "cylindrical faces");
        return false;
      }
      if (i == 0) {
        z0 = z;
        first = o;
      } else {
        // An axis has no sign; align each with the first before comparing.
        if (glm::dot(z, z0) < 0.0)
          z = -z;
        const double cosang = glm::dot(glm::normalize(z), glm::normalize(z0));
        if (cosang < 0.9962) { // > 5 degrees apart
          SetError("element " + std::to_string(i + 1) + " ('" +
                   elements[i].name + "') is not parallel to the first (" +
                   std::to_string(std::acos(std::min(1.0, cosang)) * 180.0 /
                                  3.14159265) +
                   " degrees off) — a bolt circle's holes share one axis "
                   "direction");
          return false;
        }
      }
      sum += o;
    }
    const glm::dvec3 centre = sum / static_cast<double>(elements.size());
    const glm::dvec3 toFirst = first - centre;
    if (glm::dot(toFirst, toFirst) < 1e-12) {
      SetError("the elements are concentric — a bolt circle's centres must "
               "differ (for one hole, name that hole alone)");
      return false;
    }
    m_frame = frame::Build(centre, toFirst, flip ? -z0 : z0);
    return true;
  }
  case FrameKind::Offset: {
    glm::dmat4 parent(1.0);
    if (parentId != 0) {
      const Feature* pf = ctx.FindById(parentId);
      const auto* parentFrame = dynamic_cast<const FrameFeature*>(pf);
      if (parentFrame == nullptr) {
        std::string frames;
        for (size_t i = 0; i < ctx.currentIndex; i++)
          if (dynamic_cast<const FrameFeature*>(ctx.features[i].get())) {
            if (!frames.empty())
              frames += ", ";
            frames += std::to_string(ctx.features[i]->GetId()) + " (" +
                      ctx.features[i]->GetName() + ")";
          }
        const std::string unpublished =
            pf == nullptr ? datumframe::WhyNotPublished(ctx, parentId) : "";
        SetError("parent " + std::to_string(parentId) +
                 (unpublished.empty() ? " is not an earlier Frame"
                                      : " is not published: " + unpublished) +
                 "; frames before this one: " +
                 (frames.empty() ? std::string("none (0 = the part origin)")
                                 : frames));
        return false;
      }
      parent = parentFrame->Matrix();
    }
    const glm::dmat4 t = glm::translate(
        glm::dmat4(1.0), glm::dvec3(offset[0], offset[1], offset[2]));
    const glm::dmat4 r =
        glm::rotate(glm::dmat4(1.0), glm::radians(double(rotationDeg[0])),
                    glm::dvec3(1, 0, 0)) *
        glm::rotate(glm::dmat4(1.0), glm::radians(double(rotationDeg[1])),
                    glm::dvec3(0, 1, 0)) *
        glm::rotate(glm::dmat4(1.0), glm::radians(double(rotationDeg[2])),
                    glm::dvec3(0, 0, 1));
    const glm::dmat4 m = parent * t * r;
    // Re-orthonormalize through Build so float drift never accumulates
    // down a chain of offsets.
    m_frame =
        frame::Build(glm::dvec3(m[3]), glm::dvec3(m[0]), glm::dvec3(m[2]));
    return true;
  }
  case FrameKind::Through: {
    // Each point from its Frame, written back so get_state and the editor
    // show where it resolved; then the same checks as a refusal.
    std::vector<glm::dvec3> pts;
    std::vector<std::string> labels;
    const auto resolve = [&](const char* role, DatumPoint& p) {
      std::string why;
      if (p.frameId != 0 && !frame::PointOnFrame(ctx, p.frameId, p.at, why)) {
        SetError(std::string(role) + ": " + why);
        return false;
      }
      pts.push_back(p.at);
      labels.push_back(frame::PointLabel(role, p.frameId, p.at, nullptr, &ctx));
      return true;
    };
    if (!resolve("origin", throughOrigin) || !resolve("toward", toward) ||
        (beside && !resolve("beside", *beside)))
      return false;
    if (std::string why = frame::WhyDegenerate(pts, labels, true);
        !why.empty()) {
      SetError(why);
      return false;
    }
    const glm::dvec3 z = toward.at - throughOrigin.at;
    const glm::dvec3 x =
        beside ? beside->at - throughOrigin.at : glm::dvec3(0.0);
    m_frame = frame::Build(throughOrigin.at, x, z);
    return true;
  }
  }
  SetError("unknown frame kind");
  return false;
}
