// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/AssemblyCutPush.h"

#include "cad/SketchPlane.h"
#include "core/Feature.h"
#include "core/Handedness.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"

#include <algorithm>

namespace assemblycut {

Tool Reflected(const Tool& tool) {
  const glm::dmat4 s = hand::Reflection();
  Tool out = tool;
  out.plane.origin = glm::dvec3(s * glm::dvec4(tool.plane.origin, 1.0));
  out.plane.normal = glm::dvec3(s * glm::dvec4(tool.plane.normal, 0.0));
  out.plane.xDir = glm::dvec3(s * glm::dvec4(tool.plane.xDir, 0.0));
  // S p = S o + u S x + v S y, and the reflected plane's y axis is
  // S n x S x = -S y: a point keeps its u and negates its v.
  for (opening::Loop& l : out.loops) {
    l.center.y = -l.center.y;
    for (glm::dvec2& q : l.points)
      q.y = -q.y;
    std::reverse(l.points.begin(), l.points.end());
  }
  return out;
}

Tool Reaching(const std::vector<Body>& bodies, const Tool& tool,
              AssemblyCutKind kind) {
  Tool out = tool;
  if (kind == AssemblyCutKind::Extrude) {
    const Result r = Cut(bodies, {tool});
    if (!r.error.empty() || r.removedMm3.empty() || !(r.removedMm3[0] > 0.0))
      out.loops.clear();
    return out;
  }
  std::vector<Tool> each;
  for (const opening::Loop& l : tool.loops) {
    Tool t = tool;
    t.loops = {l};
    each.push_back(std::move(t));
  }
  const Result r = Cut(bodies, each);
  out.loops.clear();
  if (!r.error.empty())
    return out;
  for (size_t i = 0; i < each.size(); i++)
    if (r.removedMm3[i] > 0.0)
      out.loops.push_back(tool.loops[i]);
  return out;
}

std::string PushRefusal(const AssemblyCut& cut, bool gui) {
  if (cut.kind == AssemblyCutKind::Hole && cut.throughAll && cut.bothSides)
    return std::string("it is a hole through all both sides of its plane, "
                       "and a part's Hole drills one way from its sketch: "
                       "pushed, it would stop where the part ends now. ") +
           (gui ? "Draw it on the face it is drilled from in the Cut tool, "
                  "or cut it as an outline"
                : "Cut it one way, from the face it is drilled from "
                  "(both_sides false), or as an extrude outline, which a "
                  "part cuts through all both ways");
  return {};
}

PartFeatures FeaturesFor(const AssemblyCut& cut, const Tool& tool) {
  PartFeatures out;
  const std::string name = cut.name.empty() ? "Assembly cut" : cut.name;
  // On the cut's own plane, not where a through tool is keyed from past the
  // part's far side: the part grown past that would stay uncut.
  const SketchPlane plane(tool.plane.origin -
                              tool.plane.normal * tool.pastPlaneMm,
                          tool.plane.normal, tool.plane.xDir);
  out.sketch = std::make_unique<SketchFeature>(name + " sketch", plane);
  if (cut.kind == AssemblyCutKind::Hole) {
    double diameter = cut.holeDiameterMm;
    for (const opening::Loop& l : tool.loops) {
      out.sketch->AddEntity(sketch::Point{l.center});
      diameter = 2.0 * l.radius;
    }
    // A through hole's depth is read by nothing: it is the Hole tool's
    // derived blind default (twice the diameter), what shows once Through
    // all is unticked, rather than the cut's length.
    auto hole = std::make_unique<HoleFeature>(
        name, 0, HoleKind::Simple, diameter,
        cut.throughAll ? 2.0 * diameter : tool.lengthMm);
    hole->fitThread = cut.fitThread;
    hole->fitKind = cut.fitThread.empty() ? std::string() : cut.fitKind;
    hole->through = cut.throughAll;
    if (!cut.throughAll)
      hole->pointAngleDeg = 180.0; // the prism's flat floor
    out.cut = std::move(hole);
    return out;
  }
  for (const opening::Loop& l : tool.loops) {
    if (l.circle) {
      out.sketch->AddEntity(sketch::Circle{l.center, l.radius});
      continue;
    }
    for (size_t i = 0; i < l.points.size(); i++)
      out.sketch->AddEntity(
          sketch::Line{l.points[i], l.points[(i + 1) % l.points.size()]});
  }
  auto extrude = std::make_unique<ExtrudeFeature>(
      name, 0, tool.lengthMm, ExtrudeMode::Cut, /*reversed=*/true);
  extrude->endMode = !cut.throughAll ? ExtrudeEnd::Blind
                     : cut.bothSides ? ExtrudeEnd::ThroughAllBoth
                                     : ExtrudeEnd::ThroughAll;
  out.cut = std::move(extrude);
  return out;
}

void SetSketchOf(Feature& f, uint64_t sketchId) {
  if (auto* h = dynamic_cast<HoleFeature*>(&f))
    h->sketchId = sketchId;
  else if (auto* e = dynamic_cast<ExtrudeFeature*>(&f))
    e->sketchId = sketchId;
}

} // namespace assemblycut
