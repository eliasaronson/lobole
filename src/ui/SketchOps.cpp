// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/Overlays.h"
#include "ui/SelectionPipeline.h"
#include "ui/SketchInteraction.h"

#include "cad/FaceSelector.h"
#include "common/Logger.h"
#include "core/Expression.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Serialization.h"
#include "core/mesh/Hull.h"
#include "core/sketch/SketchInference.h"
#include "core/sketch/SketchOrientation.h"
#include "core/sketch/SketchProfile.h"
#include "core/sketch/SketchSelection.h"
#include "core/sketch/SketchSolver.h"
#include "core/sketch/SketchSpline.h"
#include "core/sketch/SketchText.h"
#include "render/Camera.h"
#include "render/MeshRenderer.h" // LineVertex3D
#include "ui/DocumentSlots.h"
#include "ui/ExprComplete.h" // variable completion in the dim editors
#include "ui/SceneOverlays.h"
#include "ui/SketchOverlay.h"   // SelectFeature
#include "ui/SketchToolbar.h"   // BeginSketchExtrude/Revolve (Shift+E/R)
#include "ui/VariableActions.h" // name = value: a project variable

#include "imgui.h"
#include "imgui_internal.h" // GetInputTextState (re-read after a completion)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <optional>
#include <vector>

#include "ui/SketchInteractionInternal.h"

// Editing a sketch after it is drawn: applying a constraint, the derived
// operations (pattern, offset) and their parameters, and toggling
// construction geometry.
// Split out of SketchInteraction.cpp
// (docs/architecture.md#the-ui-actions-layer). The 843-line viewport router
// stays there; these are the blocks it calls into, and
// SketchInteractionInternal.h is that interface written down.

namespace ui {

namespace {
// A dimension as a status names it, by what its label reads: "the 40
// distance", "the R12 radius", "the 30.0° angle".
std::string DimensionWords(const SketchFeature& sketch, size_t ci) {
  using K = sketch::ConstraintKind;
  const sketch::Constraint& c = sketch.constraints[ci];
  const double v =
      std::abs(c.driven ? sketch::MeasureDimension(sketch, ci).value_or(c.value)
                        : c.value);
  char buf[64];
  switch (c.kind) {
  case K::Radius:
    snprintf(buf, sizeof(buf), "the R%.3g radius", v);
    break;
  case K::Diameter:
    snprintf(buf, sizeof(buf), "the \xC3\x98%.3g diameter", v);
    break;
  case K::Angle:
    snprintf(buf, sizeof(buf), "the %.1f\xC2\xB0 angle", v * 57.2957795);
    break;
  case K::ArcLength:
    snprintf(buf, sizeof(buf), "the %.3g arc length", v);
    break;
  default:
    snprintf(buf, sizeof(buf), "the %.3g distance", v);
    break;
  }
  return buf;
}

bool SameConstraint(const sketch::Constraint& x, const sketch::Constraint& y) {
  auto same = [](const sketch::PointRef& p, const sketch::PointRef& q) {
    return p.entity == q.entity && p.which == q.which;
  };
  return x.kind == y.kind && x.driven == y.driven && same(x.a, y.a) &&
         same(x.b, y.b) && same(x.c, y.c);
}
} // namespace

// A newly created dimension is born with a legible label offset — pushed off
// the measured geometry the way other CAD seeds placements — instead of at
// offset 0 (on top of it). UV units (≈mm at scale 1).
glm::dvec2 SeedLabelOffset(const SketchFeature& sk,
                           const sketch::Constraint& c) {
  using K = sketch::ConstraintKind;
  switch (c.kind) {
  case K::Distance: {
    const auto a = RefUV(sk, c.a), b = RefUV(sk, c.b);
    if (!a || !b || glm::length(*b - *a) < 1e-6f)
      return {0.0, 0.8};
    const glm::dvec2 d = glm::normalize(*b - *a);
    return glm::dvec2(-d.y, d.x) * 0.8; // perpendicular to the span
  }
  case K::DistanceX:
    return {0.0, -0.8}; // dimension line below the pair
  case K::DistanceY:
    return {-0.8, 0.0}; // dimension line left of the pair
  case K::DistancePL: {
    // Along the measured line's direction so the dim line (point → foot,
    // perpendicular to it) slides clear of both.
    const auto a = RefUV(sk, {c.b.entity, 0}), b = RefUV(sk, {c.b.entity, 1});
    if (!a || !b || glm::length(*b - *a) < 1e-6f)
      return {0.0, 0.8};
    return glm::normalize(*b - *a) * 0.8;
  }
  case K::Radius:
  case K::Diameter: {
    // Along the renderer's leader direction, clear of the rim.
    const size_t ci = sk.IndexOfEntity(c.a.entity);
    glm::dvec2 dir(0.7071, 0.7071);
    double radius = 0.0;
    if (ci != SIZE_MAX) {
      if (const auto* arc = std::get_if<sketch::Arc>(&sk.entities[ci])) {
        const double mid = 0.5 * (arc->startAngle + arc->endAngle);
        dir = {(std::cos(mid)), (std::sin(mid))};
        radius = arc->radius;
      } else if (const auto* circ =
                     std::get_if<sketch::Circle>(&sk.entities[ci])) {
        radius = circ->radius;
      }
    }
    return dir * (0.25 * radius + 0.7);
  }
  case K::ArcLength: {
    // Radially out from the arc's middle: the dimension arc runs concentric
    // with it, a little outside.
    const size_t ci = sk.IndexOfEntity(c.a.entity);
    if (ci == SIZE_MAX)
      return {0.0, 0.0};
    const auto* arc = std::get_if<sketch::Arc>(&sk.entities[ci]);
    if (arc == nullptr)
      return {0.0, 0.0};
    const double mid = 0.5 * (arc->startAngle + arc->endAngle);
    return glm::dvec2(std::cos(mid), std::sin(mid)) * (0.25 * arc->radius);
  }
  case K::Angle: {
    // Along the lines' bisector so the arc lands between them.
    const auto a0 = RefUV(sk, {c.a.entity, 0}), a1 = RefUV(sk, {c.a.entity, 1});
    const auto b0 = RefUV(sk, {c.b.entity, 0}), b1 = RefUV(sk, {c.b.entity, 1});
    if (!a0 || !a1 || !b0 || !b1)
      return {0.9, 0.9};
    const glm::dvec2 da = glm::normalize(*a1 - *a0);
    const glm::dvec2 db = glm::normalize(*b1 - *b0);
    const glm::dvec2 bis = da + db;
    return glm::length(bis) > 1e-4f ? glm::normalize(bis) * 1.2
                                    : glm::dvec2(0.9, 0.9);
  }
  default:
    return {0.0, 0.0};
  }
}

bool ApplySketchConstraint(AppState& state, sketch::ConstraintKind kind,
                           double value, const std::string& valueExpr,
                           const glm::dvec2* labelOffset, OverConstrained over,
                           const ConstraintExtras* extras) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch)
    return false;

  const auto& sel = state.sketchEdit.selected;
  using K = sketch::ConstraintKind;
  sketch::Constraint c;
  c.kind = kind;
  c.value = value;
  c.valueExpr = valueExpr;

  // Validate the selection for the constraint kind. Refs carry entity ids, so
  // resolve to the current index first (skip if the entity is gone).
  auto entityOf = [&](const sketch::PointRef& r) -> const sketch::Entity* {
    size_t idx = sketch->IndexOfEntity(r.entity);
    return idx == SIZE_MAX ? nullptr : &sketch->entities[idx];
  };
  auto isLine = [&](const sketch::PointRef& r) {
    const auto* e = entityOf(r);
    return e && std::holds_alternative<sketch::Line>(*e);
  };
  // The datum X/Y axes act as lines for the dimensional kinds (angle-to-axis,
  // distance-to-axis) — the solver registers them as fixed lines.
  auto isLineOrAxis = [&](const sketch::PointRef& r) {
    return isLine(r) || r.entity == sketch::kAxisX ||
           r.entity == sketch::kAxisY;
  };
  auto isCircle = [&](const sketch::PointRef& r) {
    const auto* e = entityOf(r);
    return e && std::holds_alternative<sketch::Circle>(*e);
  };
  auto isArc = [&](const sketch::PointRef& r) {
    const auto* e = entityOf(r);
    return e && std::holds_alternative<sketch::Arc>(*e);
  };
  auto isCurve = [&](const sketch::PointRef& r) { // circle or arc: has a radius
    return isCircle(r) || isArc(r);
  };
  auto isEllipse = [&](const sketch::PointRef& r) { // or an elliptical arc
    const auto* e = entityOf(r);
    return e && (std::holds_alternative<sketch::Ellipse>(*e) ||
                 std::holds_alternative<sketch::EllipseArc>(*e));
  };
  auto isSpline = [&](const sketch::PointRef& r) {
    const auto* e = entityOf(r);
    return e && std::holds_alternative<sketch::BSpline>(*e);
  };
  // Anything a point can lie on, or a curve can be tangent to.
  auto isAnyCurve = [&](const sketch::PointRef& r) {
    return isLine(r) || isCurve(r) || isEllipse(r) || isSpline(r);
  };
  auto isPoint = [&](const sketch::PointRef& r) {
    const auto* e = entityOf(r);
    return e && std::holds_alternative<sketch::Point>(*e);
  };

  switch (kind) {
  case K::Coincident:
  case K::Distance:
  case K::DistanceX:
  case K::DistanceY:
    if (sel.size() < 2)
      return false;
    c.a = sel[0];
    c.b = sel[1];
    break;
  case K::Horizontal:
  case K::Vertical:
    // A line, or an ellipse (its major axis).
    if (sel.empty() || !(isLine(sel[0]) || isEllipse(sel[0])))
      return false;
    c.a = {sel[0].entity, 0};
    break;
  case K::Parallel:
  case K::Perpendicular:
  case K::Equal:
    if (sel.size() < 2)
      return false;
    c.a = {sel[0].entity, 0};
    c.b = {sel[1].entity, 0};
    break;
  case K::Radius:
  case K::Diameter:
    // An ellipse goes through to the solver, whose refusal names the
    // distance-to-an-axis-end form.
    if (sel.empty() || !(isCurve(sel[0]) || isEllipse(sel[0])))
      return false;
    c.a = {sel[0].entity, 0};
    break;
  case K::Angle:
    if (sel.size() < 2 || !isLineOrAxis(sel[0]) || !isLineOrAxis(sel[1]))
      return false;
    c.a = {sel[0].entity, 0};
    c.b = {sel[1].entity, 0};
    break;
  case K::DistancePL: {
    // A point (or line endpoint) + a line: perpendicular distance. Two lines
    // = the parallel-lines distance (an endpoint of the first onto the
    // second); the first ref supplies the point, like PointOnLine.
    if (sel.size() < 2)
      return false;
    const sketch::PointRef* pt = nullptr;
    const sketch::PointRef* line = nullptr;
    if (isLineOrAxis(sel[1])) {
      pt = &sel[0];
      line = &sel[1];
    } else if (isLineOrAxis(sel[0])) {
      pt = &sel[1];
      line = &sel[0];
    } else {
      return false;
    }
    if (pt->entity == line->entity)
      return false; // point is on its own line
    c.a = *pt;
    c.b = {line->entity, 0};
    break;
  }
  case K::Tangent: {
    // Two curves, either order; a line first when there is one. Which pairs
    // the solver can hold (and where) is its call: an unsupported pair is
    // refused below with its reason.
    if (sel.size() < 2 || !isAnyCurve(sel[0]) || !isAnyCurve(sel[1]) ||
        sel[0].entity == sel[1].entity)
      return false;
    const bool swap = !isLine(sel[0]) && isLine(sel[1]);
    c.a = {sel[swap ? 1 : 0].entity, 0};
    c.b = {sel[swap ? 0 : 1].entity, 0};
    break;
  }
  case K::PointOnLine: {
    // One point + one curve (line, circle, arc, ellipse, elliptical arc,
    // spline), in either order. The point is stored verbatim (its `which`
    // selects the endpoint); the curve entity goes in b.
    if (sel.size() < 2)
      return false;
    const sketch::PointRef* pt = nullptr;
    const sketch::PointRef* line = nullptr;
    if (isPoint(sel[0]) && isAnyCurve(sel[1])) {
      pt = &sel[0];
      line = &sel[1];
    } else if (isAnyCurve(sel[0]) && isPoint(sel[1])) {
      pt = &sel[1];
      line = &sel[0];
    } else if (isAnyCurve(sel[0]) && isAnyCurve(sel[1])) {
      // A curve's point (an end, a centre) onto another curve: the one
      // picked as a point is the point; with neither, the first.
      const bool firstWhole = sel[0].which == sketch::kWholeEntity;
      const bool secondWhole = sel[1].which == sketch::kWholeEntity;
      pt = firstWhole && !secondWhole ? &sel[1] : &sel[0];
      line = pt == &sel[0] ? &sel[1] : &sel[0];
    } else {
      return false;
    }
    // A Point entity selected whole (a box select) is its one point.
    c.a = isPoint(*pt) ? sketch::PointRef{pt->entity, 0} : *pt;
    if (pt->entity == line->entity || c.a.which == sketch::kWholeEntity)
      return false; // a point on its own curve, or no point picked
    c.b = {line->entity, 0};
    break;
  }
  case K::Symmetric: {
    // Two points + a symmetry line (any order). Line → c, the two points → a/b.
    if (sel.size() < 3)
      return false;
    int lineIdx = -1;
    for (int i = 0; i < 3; i++)
      if (isLine(sel[i])) {
        lineIdx = i;
        break;
      }
    if (lineIdx < 0)
      return false;
    int p0 = -1, p1 = -1;
    for (int i = 0; i < 3; i++)
      if (i != lineIdx)
        (p0 < 0 ? p0 : p1) = i;
    c.a = sel[p0];
    c.b = sel[p1];
    c.c = {sel[lineIdx].entity, 0};
    break;
  }
  case K::Midpoint: {
    // A point + a line: the point sits at the line's midpoint.
    if (sel.size() < 2)
      return false;
    int lineIdx = isLine(sel[1]) ? 1 : (isLine(sel[0]) ? 0 : -1);
    if (lineIdx < 0)
      return false;
    c.a = sel[1 - lineIdx]; // the point (verbatim, keeps which)
    c.b = {sel[lineIdx].entity, 0};
    break;
  }
  case K::Fixed:
    if (sel.empty())
      return false;
    c.a = sel[0]; // pin this point in place
    break;
  case K::Concentric:
    if (sel.size() < 2 || !(isCurve(sel[0]) || isEllipse(sel[0])) ||
        !(isCurve(sel[1]) || isEllipse(sel[1])))
      return false;
    c.a = {sel[0].entity, 0};
    c.b = {sel[1].entity, 0};
    break;
  case K::Collinear:
    if (sel.size() < 2 || !isLine(sel[0]) || !isLine(sel[1]))
      return false;
    c.a = {sel[0].entity, 0};
    c.b = {sel[1].entity, 0};
    break;
  case K::Curvature:
    // Two curves, either order; which pairs can be G2 (and why not) is the
    // solver's call, refused below with its reason.
    if (sel.size() < 2 || !isAnyCurve(sel[0]) || !isAnyCurve(sel[1]) ||
        sel[0].entity == sel[1].entity)
      return false;
    c.a = {sel[0].entity, 0};
    c.b = {sel[1].entity, 0};
    break;
  case K::ArcLength:
    // An arc; anything else goes through to the solver, whose refusal
    // names the kind that measures it.
    if (sel.empty() || !(isAnyCurve(sel[0])))
      return false;
    c.a = {sel[0].entity, 0};
    break;
  }

  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  if (sketch::IsDimension(kind))
    c.labelOffset =
        labelOffset != nullptr ? *labelOffset : SeedLabelOffset(*sketch, c);
  // What the steps below change before the verdict, put back on a refusal.
  const std::vector<sketch::Constraint> constraintsBefore = sketch->constraints;
  const std::vector<sketch::Entity> entitiesBefore = sketch->entities;
  const auto restore = [&] {
    sketch->constraints = constraintsBefore;
    sketch->entities = entitiesBefore;
  };
  // G2 includes the tangent at the joint: a Tangent already there between
  // the same two curves is replaced, not left to repeat it.
  if (kind == K::Curvature)
    std::erase_if(sketch->constraints, [&](const sketch::Constraint& t) {
      return t.kind == K::Tangent &&
             ((t.a.entity == c.a.entity && t.b.entity == c.b.entity) ||
              (t.a.entity == c.b.entity && t.b.entity == c.a.entity));
    });
  // A Midpoint takes the place of a PointOnLine of the same point and line
  // (sketch::SubsumedBy): a centre snapped onto a line can go to its middle.
  {
    const std::vector<size_t> gone = sketch::SubsumedBy(*sketch, c);
    for (auto it = gone.rbegin(); it != gone.rend(); ++it)
      sketch->constraints.erase(sketch->constraints.begin() +
                                static_cast<std::ptrdiff_t>(*it));
  }
  // The first length dimension of a sketch drawn by eye: scale the drawing
  // to it, so the shape is kept (docs/sketching/README.md#the-first-dimension).
  sketch::RescaleOutcome rescale;
  if (extras != nullptr && extras->rescaleFirst)
    rescale = sketch::RescaleForFirstDimension(*sketch, c, value);
  if (rescale.scaled)
    c.labelOffset *= rescale.factor;
  sketch::Solver solver;
  solver.Load(*sketch);
  const sketch::SolveResult had = solver.Solve();
  std::vector<bool> driving;
  for (const sketch::Constraint& k : sketch->constraints)
    driving.push_back(!k.driven);
  sketch->constraints.push_back(c);

  // Solve and write the result back into the sketch -- unless the solver
  // cannot hold this constraint, or it constrains nothing: the sketch already
  // fixes what it says, or contradicts it. Then it says so and nothing is
  // added; a dimension the Dimension tool measured is added driven instead
  // (docs/sketching/README.md#refusals).
  sketch::AddVerdict verdict =
      sketch::JudgeAddition(had, driving, *sketch, &solver);
  bool asDriven = false;
  std::vector<size_t> replaces;
  if (!verdict.accepted) {
    const bool fallback = over == OverConstrained::AddDriven &&
                          verdict.unsupported == SIZE_MAX &&
                          sketch::IsDimension(kind) && valueExpr.empty();
    if (!fallback) {
      restore();
      state.sketchEdit.actionMsg = "Not added: " + verdict.reason;
      return false;
    }
    // The driving dimensions that already fix what it measures: each one
    // alone (the refusal's `involved`, for a repeat), named in the status
    // and offered for replacement.
    for (size_t k : verdict.involved)
      if (sketch::IsDimension(sketch->constraints[k].kind) &&
          !sketch->constraints[k].driven)
        replaces.push_back(k);
    sketch->constraints.back().driven = true;
    verdict = sketch::JudgeAddition(had, driving, *sketch, &solver);
    asDriven = true;
  }
  if (verdict.after.ok)
    solver.WriteBack(sketch->entities);

  if (extras != nullptr && !extras->newVariable.empty() && !asDriven) {
    // `name = value`: the variable and the dimension it drives, ONE undo
    // step on the project-variable history, which puts the sketch back too
    // (the extract-variables recipe, LiteralActions.cpp).
    PushProjectVarUndoWithFeatures(
        state, {{state.parts[static_cast<size_t>(state.activePart)].id,
                 sketch->GetId(), before}});
    state.projectParameters.push_back({extras->newVariable,
                                       extras->newVariableExpr,
                                       "made by a sketch dimension",
                                       value,
                                       {}});
    SyncProjectScope(state); // regenerates every part against it
  } else {
    state.document->Regenerate();
    nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
    state.commands->Execute(
        std::make_unique<ModifyFeatureCommand>(index, before, after),
        *state.document);
  }
  state.sketchEdit.selected.clear();
  if (!rescale.why.empty())
    state.sketchEdit.actionMsg = rescale.why;
  if (asDriven) {
    // `sketch` is replaced by the command; the new one is read back.
    const SketchFeature* now = ResolveActiveSketch(state);
    std::string by;
    for (size_t i = 0; now != nullptr && i < replaces.size(); i++)
      by += (i == 0                     ? ""
             : i + 1 == replaces.size() ? " or "
                                        : ", ") +
            DimensionWords(*now, replaces[i]);
    SketchEditState& edit = state.sketchEdit;
    edit.actionMsg =
        (by.empty() ? std::string("That dimension would over-constrain the "
                                  "sketch")
                    : "That is already fixed by " + by) +
        ", so it was added as a driven (reference) dimension";
    if (now != nullptr && !replaces.empty()) {
      SketchEditState::ReplaceOffer& o = edit.replaceOffer;
      o.dim = static_cast<int>(now->constraints.size()) - 1;
      o.old = replaces;
      o.msg = edit.actionMsg;
      o.count = now->constraints.size();
      o.kept = {now->constraints.back()};
      for (size_t k : replaces)
        o.kept.push_back(now->constraints[k]);
    }
  }
  return true;
}

const SketchEditState::ReplaceOffer* LiveReplaceOffer(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  SketchEditState::ReplaceOffer& o = edit.replaceOffer;
  if (o.dim < 0)
    return nullptr;
  const SketchFeature* sketch = ResolveActiveSketch(state);
  bool live = sketch != nullptr && edit.actionMsg == o.msg &&
              sketch->constraints.size() == o.count &&
              o.kept.size() == o.old.size() + 1 &&
              SameConstraint(sketch->constraints[o.dim], o.kept[0]);
  for (size_t i = 0; live && i < o.old.size(); i++)
    live = SameConstraint(sketch->constraints[o.old[i]], o.kept[i + 1]);
  if (!live)
    o = {};
  return live ? &o : nullptr;
}

bool ReplaceWithDrivenDimension(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  const SketchEditState::ReplaceOffer* o = LiveReplaceOffer(state);
  if (o == nullptr || o->old.size() != 1) {
    edit.actionMsg = "Not replaced: no single dimension to replace";
    return false;
  }
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  const size_t dim = static_cast<size_t>(o->dim), old = o->old[0];
  const nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  // Without the old one, then the new one driving at what it measures: the
  // judgement an addition gets, so this cannot over-constrain the sketch.
  SketchFeature without = *sketch;
  without.constraints.erase(without.constraints.begin() +
                            static_cast<std::ptrdiff_t>(old));
  const size_t made = dim > old ? dim - 1 : dim;
  SketchFeature after = without;
  sketch::Constraint& c = after.constraints[made];
  c.value = sketch::MeasureDimension(after, made).value_or(c.value);
  c.driven = false;
  sketch::Solver solver;
  const sketch::AddVerdict v = sketch::JudgeAddition(without, after, &solver);
  if (!v.accepted) {
    edit.actionMsg = "Not replaced: " + v.reason;
    edit.replaceOffer = {};
    return false;
  }
  sketch->constraints = after.constraints;
  if (v.after.ok)
    solver.WriteBack(sketch->entities);
  state.document->Regenerate();
  const nlohmann::json json = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, json),
      *state.document);
  edit.replaceOffer = {};
  edit.selectedConstraint = -1; // indices moved
  edit.editingDim = -1;
  edit.actionMsg.clear();
  return true;
}

bool SetConstraintDriven(AppState& state, size_t cIndex, bool driven) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  SketchEditState& edit = state.sketchEdit;
  if (!sketch || cIndex >= sketch->constraints.size())
    return false;
  sketch::Constraint& con = sketch->constraints[cIndex];
  if (!sketch::IsDimension(con.kind) || con.driven == driven)
    return false;
  if (driven && !con.valueExpr.empty()) {
    edit.actionMsg = "Not made driven: it is driven by the expression \"" +
                     con.valueExpr +
                     "\", which a driven dimension has no input for; clear "
                     "the expression first";
    return false;
  }
  const nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  sketch::Solver solver;
  if (!driven) {
    // Driving from what it measures now, so the geometry does not move; the
    // judgement is the one an addition gets.
    SketchFeature after = *sketch;
    sketch::Constraint& made = after.constraints[cIndex];
    made.value = sketch::MeasureDimension(after, cIndex).value_or(made.value);
    made.driven = false;
    const sketch::AddVerdict v = sketch::JudgeAddition(*sketch, after, &solver);
    if (!v.accepted) {
      edit.actionMsg = "Still driven: " + v.reason;
      return false;
    }
    con = made;
    if (v.after.ok)
      solver.WriteBack(sketch->entities);
  } else {
    con.value = sketch::MeasureDimension(*sketch, cIndex).value_or(con.value);
    con.driven = true;
    if (edit.editingDim == static_cast<int>(cIndex))
      edit.editingDim = -1; // nothing to edit any more
  }
  state.document->Regenerate();
  const nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  edit.actionMsg.clear();
  return true;
}

void UpdateSketchStatus(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  edit.dof = -1;
  edit.conflictingConstraints.clear();
  SketchFeature* sketch = ResolveActiveSketch(state);
  if (!sketch)
    return;
  // An EMPTY sketch is not "fully defined" -- it has nothing to define. The
  // solver answers 0 for it, honestly (no free parameters, so no degrees of
  // freedom), but 0 is also the answer that prints "Fully defined", which is
  // the app's reply to "am I done constraining?" before there is anything to
  // constrain. The first Windows tester read it as the app being wrong about
  // geometry, and it is: dof is not a status until there is geometry.
  if (sketch->entities.empty())
    return; // dof stays -1: no status
  sketch::Solver solver;
  solver.Load(
      *sketch); // solve for status only — no WriteBack, sketch unchanged
  sketch::SolveResult r = solver.Solve();
  edit.dof = r.ok ? r.dof : -1;
  edit.conflictingConstraints = r.conflictingConstraints;
  for (size_t ri : r.redundantConstraints)
    edit.conflictingConstraints.push_back(ri); // flag redundant too
  // Which entities still have free coordinates: they render in the base
  // color while fully-defined geometry turns green (the SW convention).
  edit.underDefined =
      edit.dof > 0 ? solver.UnderDefinedEntities() : std::vector<uint32_t>{};
}

bool DeleteConstraint(AppState& state, size_t cIndex) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || cIndex >= sketch->constraints.size())
    return false;
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  sketch->constraints.erase(sketch->constraints.begin() + cIndex);
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

bool ApplyPattern(AppState& state) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch)
    return false;
  auto& edit = state.sketchEdit;
  std::vector<uint32_t> sources; // unique selected ids
  for (const auto& r : edit.selected) {
    bool seen = false;
    for (uint32_t s : sources)
      seen |= (s == r.entity);
    if (!seen)
      sources.push_back(r.entity);
  }
  if (sources.empty()) {
    edit.actionMsg = "Pattern: select the geometry to pattern first.";
    return false;
  }
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  std::vector<uint32_t> gen =
      edit.patternCircular
          ? sketch->AddCircularPattern(
                sources, edit.patternCenter, glm::radians(edit.patternAngleDeg),
                edit.patternCount, edit.linkGenerative,
                edit.patternCenterRef.entity, edit.patternCenterRef.which)
          : sketch->AddLinearPattern(sources, edit.patternStep,
                                     edit.patternCount, edit.linkGenerative,
                                     edit.patternStep2, edit.patternCount2);
  if (gen.empty()) {
    edit.actionMsg = "Pattern: nothing generated (count must be >= 2).";
    return false;
  }
  // A linked pattern keeps what was typed: its op is bound to the texts
  // (docs/sketching/README.md#patterns-that-are-expressions). An unlinked
  // one is copies, with nothing to keep a text on.
  if (edit.linkGenerative && !sketch->derived.empty()) {
    sketch::DerivedOp& op = sketch->derived.back();
    op.count.expr = edit.patternCountExpr;
    if (edit.patternCircular) {
      if (edit.patternCenterRef.entity == 0)
        op.vecExpr = edit.patternCenterExpr;
      op.scalarExpr = edit.patternAngleExpr;
    } else {
      op.vecExpr = edit.patternStepExpr;
      op.count2.expr = edit.patternCount2Expr;
      if (edit.patternCount2 > 1)
        op.vec2Expr = edit.patternStep2Expr;
    }
  }
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  edit.actionMsg.clear();
  edit.selected.clear();
  edit.tool = SketchTool::Select; // applied: the session is done
  return true;
}

bool ApplyOffset(AppState& state) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch)
    return false;
  auto& edit = state.sketchEdit;
  std::vector<uint32_t> chain; // unique selected ids
  for (const auto& r : edit.selected) {
    bool seen = false;
    for (uint32_t s : chain)
      seen |= (s == r.entity);
    if (!seen)
      chain.push_back(r.entity);
  }
  if (chain.empty()) {
    edit.actionMsg = "Offset: select a closed loop (its edges) first.";
    return false;
  }
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  auto gen =
      sketch->OffsetChain(chain, edit.offsetDistance, edit.offsetJoinArc);
  if (gen.empty()) {
    edit.actionMsg = "Offset: the selection must form a single closed loop.";
    return false;
  }
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  edit.actionMsg.clear();
  edit.selected.clear();
  edit.tool = SketchTool::Select; // applied: the session is done
  return true;
}

bool EditPatternParams(AppState& state, size_t opIndex, glm::dvec2 vec,
                       double scalar, int count, glm::dvec2 vec2, int count2) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  count2 = std::max(1, count2);
  if (!sketch || opIndex >= sketch->derived.size() || count < 2)
    return false;
  sketch::DerivedOp& op = sketch->derived[opIndex];
  if (op.vec == vec && op.scalar == scalar && op.count == count &&
      op.vec2 == vec2 && op.count2 == count2)
    return false; // no change
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  op.vec = vec;       // linear step / circular centre
  op.scalar = scalar; // circular step angle (radians); unused for linear
  op.count = count;
  op.vec2 = vec2; // v50: second linear grid direction (count2 = 1 → 1D)
  op.count2 = count2;
  sketch->RegenerateDerived();
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

bool EditPatternOp(AppState& state, size_t opIndex,
                   const sketch::DerivedOp& edited) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || opIndex >= sketch->derived.size())
    return false;
  if (edited.count < 1 || edited.count2 < 1) {
    state.sketchEdit.actionMsg = "a pattern's count is at least 1";
    return false;
  }
  sketch::DerivedOp& op = sketch->derived[opIndex];
  if (op.vec == edited.vec && op.scalar == edited.scalar &&
      op.count == edited.count && op.vec2 == edited.vec2 &&
      op.count2 == edited.count2 && op.vecExpr == edited.vecExpr &&
      op.vec2Expr == edited.vec2Expr && op.scalarExpr == edited.scalarExpr)
    return false; // no change
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  op.vec = edited.vec;
  op.vecExpr = edited.vecExpr;
  op.scalar = edited.scalar;
  op.scalarExpr = edited.scalarExpr;
  op.count = edited.count;
  op.vec2 = edited.vec2;
  op.vec2Expr = edited.vec2Expr;
  op.count2 = edited.count2;
  sketch->RegenerateDerived();
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

bool SetPatternCount(AppState& state, size_t opIndex, int count) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || opIndex >= sketch->derived.size())
    return false;
  const sketch::DerivedOp& op = sketch->derived[opIndex];
  return EditPatternParams(state, opIndex, op.vec, op.scalar, count);
}

bool EditDimensionValue(AppState& state, int dimIndex, double value) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || dimIndex < 0 || dimIndex >= (int)sketch->constraints.size())
    return false;
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  sketch->constraints[dimIndex].value = value;
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

bool RemovePattern(AppState& state, size_t opIndex) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || opIndex >= sketch->derived.size())
    return false;
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  sketch->RemoveDerivedOp(opIndex); // drops the op + its generated entities
  sketch->RegenerateDerived();
  sketch::Solver solver;
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

// Shared solve→regen→one-undo-step tail for the op edits below.
static void CommitOpEdit(AppState& state, SketchFeature& sketch, size_t index,
                         const nlohmann::json& before) {
  sketch.RegenerateDerived();
  sketch::Solver solver;
  solver.Load(sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch.entities);
  sketch.RegenerateDerived();
  state.document->Regenerate();
  nlohmann::json after = DocumentIO::FeatureToJson(sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
}

bool EditOpSources(AppState& state, size_t opIndex,
                   const std::vector<uint32_t>& ids) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || opIndex >= sketch->derived.size())
    return false;
  sketch::DerivedOp& op = sketch->derived[opIndex];
  std::vector<uint32_t> clean;
  for (uint32_t id : ids) {
    if (op.kind == sketch::DerivedKind::Mirror && id == op.axisEntity)
      continue;        // the axis can't mirror itself
    bool self = false; // the op's own outputs can't be its inputs
    for (const auto& in : op.instances)
      self |= (in.genId == id);
    if (self || sketch->IndexOfEntity(id) == SIZE_MAX)
      continue;
    bool seen = false;
    for (uint32_t s : clean)
      seen |= (s == id);
    if (!seen)
      clean.push_back(id);
  }
  if (clean.empty()) {
    state.sketchEdit.actionMsg = "Select at least one source entity.";
    return false;
  }
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  op.sourceIds = std::move(clean);
  CommitOpEdit(state, *sketch, index, before);
  return true;
}

bool EditOpAxis(AppState& state, size_t opIndex, uint32_t axisEntity) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || opIndex >= sketch->derived.size())
    return false;
  sketch::DerivedOp& op = sketch->derived[opIndex];
  if (op.kind != sketch::DerivedKind::Mirror)
    return false;
  const size_t ai = sketch->IndexOfEntity(axisEntity);
  const bool isLine = sketch::IsDatum(axisEntity) ||
                      (ai != SIZE_MAX && std::holds_alternative<sketch::Line>(
                                             sketch->entities[ai]));
  if (!isLine) {
    state.sketchEdit.actionMsg =
        "Mirror: the axis must be a line or an X/Y axis.";
    return false;
  }
  bool self = false; // an op output can't be its own axis
  for (const auto& in : op.instances)
    self |= (in.genId == axisEntity);
  if (self) {
    state.sketchEdit.actionMsg = "Pick an axis the mirror doesn't generate.";
    return false;
  }
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  op.axisEntity = axisEntity;
  CommitOpEdit(state, *sketch, index, before);
  return true;
}

bool ToggleConstruction(AppState& state) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (!sketch || state.sketchEdit.selected.empty())
    return false;

  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  // Flip each selected entity; toggle relative to the first one's current state
  // so a mixed selection ends up consistent.
  bool anyConstruction = false;
  for (const auto& r : state.sketchEdit.selected) {
    size_t idx = sketch->IndexOfEntity(r.entity);
    if (idx != SIZE_MAX && sketch::IsConstruction(sketch->entities[idx]))
      anyConstruction = true;
  }
  const bool target = !anyConstruction;
  for (const auto& r : state.sketchEdit.selected) {
    size_t idx = sketch->IndexOfEntity(r.entity);
    if (idx != SIZE_MAX)
      sketch::SetConstruction(sketch->entities[idx], target);
  }

  state.document->Regenerate(); // profile changes when a line leaves/enters it
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

// ---- Text tool -------------------------------------------------------------

namespace {

// The label the Tool window's fields describe, at `anchor`.
sketch::Text TextFromToolState(const SketchEditState& edit, glm::dvec2 anchor,
                               double angle, double spacing) {
  const std::vector<std::string>& fonts = sketch::TextFontNames();
  sketch::Text t;
  t.anchor = anchor;
  t.text = edit.textString;
  t.font = fonts[static_cast<size_t>(
      std::clamp(edit.textFont, 0, static_cast<int>(fonts.size()) - 1))];
  t.height = edit.textHeight;
  t.angle = angle;
  t.spacing = spacing;
  t.halign = static_cast<sketch::TextHAlign>(std::clamp(edit.textHAlign, 0, 2));
  t.valign = static_cast<sketch::TextVAlign>(std::clamp(edit.textVAlign, 0, 3));
  return t;
}

} // namespace

void FilletToolActivated(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  edit.filletFirst = 0;
  if (edit.filletRadius > 0.0)
    return;
  if (SketchFeature* sketch = ResolveActiveSketch(state))
    edit.filletRadius = SketchGridFor(state, *sketch).step;
}

void TextToolActivated(AppState& state) {
  SketchEditState& edit = state.sketchEdit;
  SketchFeature* sketch = ResolveActiveSketch(state);
  if (sketch == nullptr)
    return;
  // One selected label: edit it rather than place a new one.
  const sketch::Text* picked = nullptr;
  for (const sketch::PointRef& r : edit.selected) {
    const size_t i = sketch->IndexOfEntity(r.entity);
    if (i == SIZE_MAX)
      continue;
    const auto* t = std::get_if<sketch::Text>(&sketch->entities[i]);
    if (t == nullptr || (picked != nullptr && picked->id != t->id)) {
      picked = nullptr;
      break;
    }
    picked = t;
  }
  if (picked != nullptr) {
    const std::vector<std::string>& fonts = sketch::TextFontNames();
    edit.textEditId = picked->id;
    edit.textString = picked->text;
    edit.textHeight = picked->height;
    edit.textFont = static_cast<int>(
        std::find(fonts.begin(), fonts.end(), picked->font) - fonts.begin());
    edit.textHAlign = static_cast<int>(picked->halign);
    edit.textVAlign = static_cast<int>(picked->valign);
    return;
  }
  // The default cap height is the sketch's, never a literal
  // (docs/ui/tool-sessions.md#defaults-and-refusals): five cells of the grid,
  // which is itself sized from the sketch and the part around it.
  if (edit.textHeight <= 0.0f)
    edit.textHeight = 5.0f * SketchGridFor(state, *sketch).step;
}

bool PlaceSketchText(AppState& state, glm::dvec2 uv) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  if (sketch == nullptr)
    return false;
  SketchEditState& edit = state.sketchEdit;
  if (edit.textHeight <= 0.0f)
    TextToolActivated(state);
  const sketch::Text t = TextFromToolState(edit, uv, 0.0, 0.0);
  if (auto geo = sketch::BuildTextGeometry(t); !geo) {
    edit.textError = geo.error();
    return false;
  }
  edit.textError.clear();
  edit.textEditId = CommitEntity(state, *sketch, index, t, false);
  return true;
}

bool ApplyTextEdit(AppState& state) {
  size_t index = 0;
  SketchFeature* sketch = ResolveActiveSketch(state, &index);
  SketchEditState& edit = state.sketchEdit;
  if (sketch == nullptr || edit.textEditId == 0)
    return false;
  const size_t i = sketch->IndexOfEntity(edit.textEditId);
  const auto* old =
      i == SIZE_MAX ? nullptr : std::get_if<sketch::Text>(&sketch->entities[i]);
  if (old == nullptr) {
    edit.textEditId = 0; // the label went (undo, delete)
    return false;
  }
  sketch::Text t =
      TextFromToolState(edit, old->anchor, old->angle, old->spacing);
  t.id = old->id;
  t.construction = old->construction;
  if (auto geo = sketch::BuildTextGeometry(t); !geo) {
    edit.textError = geo.error();
    return false;
  }
  edit.textError.clear();
  nlohmann::json before = DocumentIO::FeatureToJson(*sketch);
  sketch->entities[i] = t;
  sketch::Solver solver; // the box corners moved: constraints on them follow
  solver.Load(*sketch);
  if (solver.Solve().ok)
    solver.WriteBack(sketch->entities);
  sketch->RegenerateDerived();
  nlohmann::json after = DocumentIO::FeatureToJson(*sketch);
  state.commands->Execute(
      std::make_unique<ModifyFeatureCommand>(index, before, after),
      *state.document);
  return true;
}

namespace {

// Corners of a polygon tangent to the conic C + a cos t û + b sin t v̂ over
// t in [t0, t0 + sweep], with its two ends: the curve lies inside their
// hull. A polygon tangent to a circle maps to one tangent to the ellipse it
// is the affine image of, so one rule serves both.
void TangentChain(const glm::dvec2& c, double a, double b, double rotation,
                  double t0, double sweep, bool closed,
                  std::vector<glm::dvec2>& out) {
  constexpr double kStep = 2.0 * M_PI / 64.0;
  const int m = std::max(1, static_cast<int>(std::ceil(sweep / kStep - 1e-9)));
  const double step = sweep / m;
  const double grow = 1.0 / std::cos(0.5 * step);
  const glm::dvec2 u(std::cos(rotation), std::sin(rotation));
  const glm::dvec2 v(-u.y, u.x);
  const auto at = [&](double t, double scale) {
    return c + scale * (a * std::cos(t) * u + b * std::sin(t) * v);
  };
  if (!closed) {
    out.push_back(at(t0, 1.0));
    out.push_back(at(t0 + sweep, 1.0));
  }
  for (int i = 0; i < m; i++)
    out.push_back(at(t0 + (i + 0.5) * step, grow));
}

// Points whose convex hull holds the entity's whole curve -- not the points
// it is picked by, which give a circle only its centre: a circle's or an
// ellipse's tangent polygon, an arc's tangent chain between its ends, a
// spline's control polygon refined by knot insertion (a B-spline lies in
// its poles' hull, and inserting knots closes the poles in on it), a
// label's glyph outlines as drawn.
std::vector<glm::dvec2> HullPointsOf(const sketch::Entity& e) {
  std::vector<glm::dvec2> out;
  if (const auto* p = std::get_if<sketch::Point>(&e)) {
    out.push_back(p->p);
  } else if (const auto* l = std::get_if<sketch::Line>(&e)) {
    out = {l->a, l->b};
  } else if (const auto* c = std::get_if<sketch::Circle>(&e)) {
    TangentChain(c->center, c->radius, c->radius, 0.0, 0.0, 2.0 * M_PI, true,
                 out);
  } else if (const auto* a = std::get_if<sketch::Arc>(&e)) {
    TangentChain(a->center, a->radius, a->radius, 0.0, a->startAngle,
                 a->endAngle - a->startAngle, false, out);
  } else if (const auto* el = std::get_if<sketch::Ellipse>(&e)) {
    TangentChain(el->center, el->rMajor, el->rMinor, el->rotation, 0.0,
                 2.0 * M_PI, true, out);
  } else if (const auto* ea = std::get_if<sketch::EllipseArc>(&e)) {
    TangentChain(ea->center, ea->rMajor, ea->rMinor, ea->rotation,
                 ea->startParam, ea->endParam - ea->startParam, false, out);
  } else if (const auto* bs = std::get_if<sketch::BSpline>(&e)) {
    const int p = sketch::BSplineDegree(*bs);
    std::vector<glm::dvec2> poles = bs->poles;
    if (p >= 2) {
      std::vector<double> knots = sketch::SplineKnots(*bs);
      const std::vector<double> spans = knots;
      for (size_t i = 0; i + 1 < spans.size(); i++) {
        const double lo = spans[i], hi = spans[i + 1];
        if (hi <= lo)
          continue;
        for (int k = 1; k < 8; k++)
          sketch::InsertKnot(knots, poles, p, lo + (hi - lo) * k / 8.0);
      }
    }
    out = std::move(poles);
  } else {
    for (const auto& line : sketch::TessellateEntityPolylines(e))
      out.insert(out.end(), line.begin(), line.end());
  }
  return out;
}

} // namespace

std::expected<std::vector<uint32_t>, std::string>
AddSketchHull(SketchFeature& sketch, const std::vector<glm::dvec2>& points,
              const std::vector<uint32_t>& entities, bool construction) {
  std::vector<glm::dvec2> pts = points;
  if (!entities.empty()) {
    for (uint32_t eid : entities) {
      const size_t idx = sketch.IndexOfEntity(eid);
      if (idx == SIZE_MAX)
        return std::unexpected("sketch_hull: unknown entity id " +
                               std::to_string(eid));
      const std::vector<glm::dvec2> more = HullPointsOf(sketch.entities[idx]);
      pts.insert(pts.end(), more.begin(), more.end());
    }
  }
  const auto hullPts = hull::Compute2D(pts);
  if (!hullPts)
    return std::unexpected("sketch_hull: " + hullPts.error());

  const size_t n = hullPts->size();
  std::vector<uint32_t> lineIds;
  lineIds.reserve(n);
  for (size_t i = 0; i < n; i++) {
    sketch::Line line;
    line.a = (*hullPts)[i];
    line.b = (*hullPts)[(i + 1) % n];
    line.construction = construction;
    lineIds.push_back(sketch.AddEntity(line));
  }
  for (size_t i = 0; i < n; i++) {
    sketch::Constraint c;
    c.kind = sketch::ConstraintKind::Coincident;
    c.a = {lineIds[i], 1};
    c.b = {lineIds[(i + 1) % n], 0};
    sketch.constraints.push_back(c);
  }
  return lineIds;
}

} // namespace ui
