// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/OpeningFeature.h"

#include "cad/SketchPlane.h"
#include "core/BodyMode.h"
#include "core/Document.h"
#include "core/sheet/Unfold.h"
#include "core/sketch/SketchProfile.h"

#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <deque>
#include <mutex>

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
    if (ctx.sheetMetal != nullptr) {
      // Sheet metal: cut as NormalCut does, square to the metal, so the
      // part still knows its bends and the flat pattern carries the opening
      // (docs/sheetmetal/README.md#openings).
      const SketchPlane face(cut.plane.origin, cut.plane.normal,
                             cut.plane.xDir);
      const CADShape cap = sketch::BuildPrism(face, ProfileOf(cut), 1.0, false);
      std::vector<TopoDS_Face> profiles;
      const glm::dvec3& n = cut.plane.normal;
      const gp_Dir normal(n.x, n.y, n.z);
      const gp_Pnt origin(cut.plane.origin.x, cut.plane.origin.y,
                          cut.plane.origin.z);
      if (cap.IsValid())
        for (TopExp_Explorer ex(cap.GetShape(), TopAbs_FACE); ex.More();
             ex.Next()) {
          const TopoDS_Face f = TopoDS::Face(ex.Current());
          BRepAdaptor_Surface surf(f);
          if (surf.GetType() != GeomAbs_Plane)
            continue;
          const gp_Pln pln = surf.Plane();
          if (pln.Axis().Direction().IsParallel(normal, 1e-6) &&
              pln.Distance(origin) < 1e-4)
            profiles.push_back(f);
        }
      if (profiles.empty()) {
        SetError("an opening's outline could not be made a face");
        return false;
      }
      std::string why;
      auto res = sheet::NormalCut(*body, *ctx.sheetMetal, profiles, normal,
                                  GetId(), &why);
      if (!res) {
        SetError(why.empty() ? "the opening's cut through the sheet failed"
                             : why);
        return false;
      }
      body->shape = std::move(res->shape);
      body->elementMap = std::move(res->map);
      body->bends = std::move(res->bends);
      continue;
    }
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

namespace {
std::mutex g_beforeMutex;
std::deque<std::pair<size_t, std::shared_ptr<const std::vector<Body>>>>
    g_before;
size_t g_beforeRebuilds = 0;
size_t g_beforeExecuted = 0; // the features those rebuilds executed
} // namespace

std::shared_ptr<const std::vector<Body>> BodiesBefore(const Document& doc,
                                                      size_t index) {
  // borrowed: the list lives in the document, or in its regeneration cache
  const auto borrow = [](const std::vector<Body>& b) {
    return std::shared_ptr<const std::vector<Body>>(std::shared_ptr<void>(),
                                                    &b);
  };
  if (index >= doc.FeatureCount())
    return borrow(doc.GetBodies());
  if (index > 0)
    if (const std::vector<Body>* b = doc.CachedBodiesAfter(index - 1))
      return borrow(*b);
  const size_t hash = index > 0 ? doc.ChainHashAt(index - 1) : 0;
  {
    std::lock_guard lock(g_beforeMutex);
    if (hash != 0)
      for (const auto& [h, bodies] : g_before)
        if (h == hash)
          return bodies;
  }
  // Rebuilt outside the lock: an open's read warms these on its workers
  // (ui::ReadProject), and the frame's own lookup must not wait on one.
  // The document's own bodies, adopted (nothing executes), then the
  // history up to the feature: a plain copy rebuilt the whole of it first,
  // the feature and all after it included.
  const std::unique_ptr<Document> copy = Document::CopyWithGeometry(doc);
  size_t executed = copy->LastRegenStats().executed;
  copy->SetRollback(static_cast<int>(index));
  executed += copy->LastRegenStats().executed;
  auto bodies = std::make_shared<const std::vector<Body>>(copy->GetBodies());
  std::lock_guard lock(g_beforeMutex);
  g_beforeRebuilds++;
  g_beforeExecuted += executed;
  if (hash != 0) {
    g_before.emplace_back(hash, bodies);
    if (g_before.size() > 8)
      g_before.pop_front();
  }
  return bodies;
}

size_t BodiesBeforeRebuilds() {
  std::lock_guard lock(g_beforeMutex);
  return g_beforeRebuilds;
}

size_t BodiesBeforeExecuted() {
  std::lock_guard lock(g_beforeMutex);
  return g_beforeExecuted;
}
