// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/DatumAxisFeature.h"

#include "common/Logger.h"
#include "core/features/FrameFeature.h"

#include <glm/geometric.hpp>

DatumAxisFeature::DatumAxisFeature(const std::string& name, DatumAxisKind kind)
    : kind(kind) {
  m_name = name;
}

bool DatumAxisFeature::Execute(RegenContext& ctx) {
  // What a failed evaluation leaves is the default, as on a fresh object
  // -- never the last good one, which a dependent would build on.
  m_origin = glm::dvec3(0.0);
  m_dir = glm::dvec3(1.0, 0.0, 0.0);
  m_fitReport = nlohmann::json();
  switch (kind) {
  case DatumAxisKind::GlobalX:
    m_origin = glm::dvec3(0.0);
    m_dir = glm::dvec3(1.0, 0.0, 0.0);
    return true;
  case DatumAxisKind::GlobalY:
    m_origin = glm::dvec3(0.0);
    m_dir = glm::dvec3(0.0, 1.0, 0.0);
    return true;
  case DatumAxisKind::GlobalZ:
    m_origin = glm::dvec3(0.0);
    m_dir = glm::dvec3(0.0, 0.0, 1.0);
    return true;
  case DatumAxisKind::TwoPoints: {
    glm::dvec3* p[2] = {&p0, &p1};
    for (size_t i = 0; i < 2; i++) {
      std::string why;
      if (pFrame[i] != 0 && !frame::PointOnFrame(ctx, pFrame[i], *p[i], why)) {
        SetError("point " + std::to_string(i + 1) + ": " + why);
        return false;
      }
    }
    if (std::string why = frame::WhyDegenerate(
            {p0, p1},
            {frame::PointLabel("point 1", pFrame[0], p0, nullptr, &ctx),
             frame::PointLabel("point 2", pFrame[1], p1, nullptr, &ctx)},
            false);
        !why.empty()) {
      SetError(why);
      return false;
    }
    const glm::dvec3 d = p1 - p0;
    m_origin = p0;
    m_dir = glm::normalize(d);
    return true;
  }
  case DatumAxisKind::SketchLine: {
    // Reuse the shared sketch-line resolution (FindById + zero-length guard).
    AxisRef ref;
    ref.kind = AxisRef::Kind::SketchLine;
    ref.sketchId = sketchId;
    ref.entityId = entityId;
    if (!ResolveAxis(ctx, ref, m_origin, m_dir)) {
      SetError("sketch line not found or degenerate");
      return false;
    }
    return true;
  }
  case DatumAxisKind::FromFit: {
    if (fit.kind != mesh::Kind::Cylinder && fit.kind != mesh::Kind::Cone &&
        fit.kind != mesh::Kind::Torus) {
      SetError(std::string("a datum axis fits a cylinder, a cone or a "
                           "torus, not a ") +
               mesh::KindName(fit.kind) +
               (fit.kind == mesh::Kind::Plane
                    ? " (a plane is a DatumPlane from_fit)"
                    : " (a sphere has no axis: fit_primitive gives its "
                      "centre)"));
      return false;
    }
    meshfit::Result r;
    std::string error;
    if (!meshfit::Refit(ctx, fit, r, error)) {
      SetError(error);
      return false;
    }
    const mesh::FitResult& f = r.region.fit;
    m_dir = glm::normalize(meshfit::CanonicalAxis(f));
    // A cone's apex, a torus's centre; a cylinder's axis point nearest the
    // seed.
    m_origin = f.kind != mesh::Kind::Cylinder
                   ? f.origin
                   : f.origin + glm::dot(fit.pointMm - f.origin, m_dir) * m_dir;
    m_fitReport = meshfit::ResultJson(r);
    return true;
  }
  }
  return false;
}

std::string DatumAxisFeature::WhyRefusedOn(const std::vector<Body>& input,
                                           const Document& doc) const {
  (void)input;
  if (kind != DatumAxisKind::TwoPoints)
    return {};
  const auto copy = frame::EvaluatedCopy(*this, doc);
  const auto& self = static_cast<const DatumAxisFeature&>(*copy);
  glm::dvec3 p[2] = {self.p0, self.p1};
  std::vector<std::string> labels;
  for (size_t i = 0; i < 2; i++) {
    std::string why;
    if (pFrame[i] != 0 &&
        !frame::PointOnFrame(doc, *this, pFrame[i], p[i], why))
      return "point " + std::to_string(i + 1) + ": " + why;
    labels.push_back(frame::PointLabel("point " + std::to_string(i + 1),
                                       pFrame[i], p[i], &doc));
  }
  return frame::WhyDegenerate({p[0], p[1]}, labels, false);
}
