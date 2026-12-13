// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/OpeningFeature.h"

#include "cad/SketchPlane.h"
#include "core/BodyMode.h"
#include "core/sketch/SketchProfile.h"

#include <algorithm>

OpeningFeature::OpeningFeature(const std::string& name) { m_name = name; }

namespace {

// The cut's outlines as a sketch profile's loops.
std::vector<sketch::Loop> ProfileOf(const opening::Cut& cut) {
  std::vector<sketch::Loop> loops;
  for (const opening::Loop& l : cut.loops) {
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

bool OpeningFeature::Execute(RegenContext& ctx) {
  auto body =
      std::find_if(ctx.bodies.begin(), ctx.bodies.end(),
                   [&](const Body& b) { return b.createdBy == bodyId; });
  if (body == ctx.bodies.end()) {
    SetError("the body its openings go through (made by feature " +
             std::to_string(bodyId) +
             ") is no longer in the part: the assembly's next solve says "
             "which opening");
    return false;
  }
  for (const opening::Cut& cut : cuts) {
    if (cut.loops.empty())
      continue;
    // From half the wall outside the face to half past the far one.
    const double depth = std::max(cut.depthMm, 1e-3);
    const SketchPlane plane(cut.plane.origin + cut.plane.normal * (depth / 2.0),
                            cut.plane.normal, cut.plane.xDir);
    ElementMap map;
    std::string why;
    const CADShape prism = sketch::BuildPrismNamed(
        plane, ProfileOf(cut), 2.0 * depth, true, GetId(), map, &why);
    if (!prism.IsValid()) {
      SetError(why.empty() ? "an opening's outline could not be made a solid"
                           : why);
      return false;
    }
    CheckedBoolean res =
        CheckedBooleanNamed(GetName(), BooleanOp::Subtract, body->name,
                            body->shape, body->elementMap, prism, map, GetId());
    if (!res.shape.IsValid()) {
      SetError(!res.error.empty()     ? res.error
               : !res.refusal.empty() ? res.refusal
                                      : "the opening's cut failed");
      return false;
    }
    if (!res.warning.empty())
      SetWarning(res.warning);
    body->shape = std::move(res.shape);
    body->elementMap = std::move(res.map);
  }
  return true;
}
