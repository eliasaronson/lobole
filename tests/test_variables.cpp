// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/VariableActions.h"
#include "ui/VariablesPanel.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <unistd.h>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

static const SketchPlane kXY(PlaneType::XY);

// Four lines at exact corners, chainable without a solve (same recipe as
// test_extrude.cpp).
static uint32_t AddRect(SketchFeature& sk, glm::vec2 c1, glm::vec2 c2) {
  glm::vec2 a{c1.x, c1.y}, b{c2.x, c1.y}, c{c2.x, c2.y}, d{c1.x, c2.y};
  uint32_t first = sk.AddEntity(sketch::Line{a, b});
  sk.AddEntity(sketch::Line{b, c});
  sk.AddEntity(sketch::Line{c, d});
  sk.AddEntity(sketch::Line{d, a});
  return first;
}

// A document with a 4x2 rectangle sketch and an extrude; returns the extrude.
static ExtrudeFeature* MakeExtrudedRect(Document& doc, double distance) {
  auto sk = std::make_unique<SketchFeature>("Sketch1", kXY);
  AddRect(*sk, {0, 0}, {4, 2});
  doc.AddFeature(std::move(sk));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>(
      "Extrude1", sketchId, distance, ExtrudeMode::NewBody));
  return dynamic_cast<ExtrudeFeature*>(doc.GetFeature(1));
}

// --- Parameter table ---------------------------------------------------------

TEST_CASE("Parameters evaluate in dependency order", "[variables]") {
  Document doc;
  // Deliberately defined before its dependency: topo-sort must handle it.
  CHECK(doc.SetParameter("length", "width * 2"));
  CHECK(doc.SetParameter("width", "20"));

  CHECK_THAT(doc.FindParameter("width")->value, WithinRel(20.0));
  CHECK_THAT(doc.FindParameter("length")->value, WithinRel(40.0));
  CHECK(doc.FindParameter("length")->error.empty());

  // Editing the upstream parameter re-evaluates dependents.
  doc.SetParameter("width", "5");
  CHECK_THAT(doc.FindParameter("length")->value, WithinRel(10.0));
}

TEST_CASE("Invalid and reserved parameter names are refused", "[variables]") {
  Document doc;
  CHECK_FALSE(doc.SetParameter("2x", "1"));
  CHECK_FALSE(doc.SetParameter("a b", "1"));
  CHECK_FALSE(doc.SetParameter("pi", "1"));
  CHECK_FALSE(doc.SetParameter("sin", "1"));
  CHECK(doc.GetParameters().empty());
}

TEST_CASE("Parameter cycles are reported and keep last good values",
          "[variables]") {
  Document doc;
  doc.SetParameter("a", "2");
  doc.SetParameter("b", "a + 1");
  CHECK_THAT(doc.FindParameter("b")->value, WithinRel(3.0));

  // Introduce a cycle: a <-> b. Both flagged, values stay at last good.
  doc.SetParameter("a", "b * 2");
  CHECK_FALSE(doc.FindParameter("a")->error.empty());
  CHECK_FALSE(doc.FindParameter("b")->error.empty());
  CHECK_THAT(doc.FindParameter("a")->value, WithinRel(2.0));
  CHECK_THAT(doc.FindParameter("b")->value, WithinRel(3.0));

  // Break the cycle: errors clear, evaluation resumes.
  doc.SetParameter("a", "4");
  CHECK(doc.FindParameter("a")->error.empty());
  CHECK(doc.FindParameter("b")->error.empty());
  CHECK_THAT(doc.FindParameter("b")->value, WithinRel(5.0));
}

TEST_CASE("A parameter with an unknown reference keeps its last good value",
          "[variables]") {
  Document doc;
  doc.SetParameter("d", "7");
  doc.SetParameter("d", "nonsense + 1");
  CHECK_FALSE(doc.FindParameter("d")->error.empty());
  CHECK_THAT(doc.FindParameter("d")->value, WithinRel(7.0));
}

// --- Features follow parameter edits -----------------------------------------

TEST_CASE("Expression-driven extrude follows a parameter edit", "[variables]") {
  Document doc;
  doc.SetParameter("depth", "3");
  ExtrudeFeature* ext = MakeExtrudedRect(doc, 1.0);
  ext->distance.expr = "depth * 2";
  doc.Regenerate();

  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(ext->distance, WithinRel(6.0));
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(8.0 * 6.0, 1e-6));

  // The one-line pitch of the whole feature: change depth, the solid updates.
  doc.SetParameter("depth", "5");
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(8.0 * 10.0, 1e-6));
}

#ifdef HAVE_PLANEGCS
TEST_CASE("Expression-driven sketch dimension re-solves during regeneration",
          "[variables]") {
  Document doc;
  doc.SetParameter("r", "1.5");

  auto skOwned = std::make_unique<SketchFeature>("Sketch1", kXY);
  const uint32_t circleId = skOwned->AddEntity(sketch::Circle{{0, 0}, 1.0});
  sketch::Constraint radius;
  radius.kind = sketch::ConstraintKind::Radius;
  radius.a = {circleId, 0};
  radius.value = 1.0;
  radius.valueExpr = "r";
  skOwned->constraints.push_back(radius);
  doc.AddFeature(std::move(skOwned));

  auto* sk = dynamic_cast<SketchFeature*>(doc.GetFeature(0));
  REQUIRE(sk != nullptr);
  const auto circleRadius = [&] {
    return std::get<sketch::Circle>(sk->entities[sk->IndexOfEntity(circleId)])
        .radius;
  };
  CHECK_THAT(circleRadius(), WithinRel(1.5, 1e-9));

  doc.SetParameter("r", "4");
  CHECK_THAT(circleRadius(), WithinRel(4.0, 1e-9));
}

// An ANGLE dimension through everything that carries it: the expression in
// degrees, VisitExprs' conversion to the radians the solver takes, the
// solve, the extrude, and the measure tool on the solid. The two faces a
// 30-degree corner makes stand at 180 - 30 between their outward normals,
// on the side of the base line the sketch was drawn on -- and at 130 when
// the variable says 50. The solver's own test checks |angle| only.
TEST_CASE("An angle dimension's variable is the angle the solid measures",
          "[variables][sketch]") {
  Document doc;
  doc.SetParameter("theta", "30");
  auto skOwned = std::make_unique<SketchFeature>("Sketch1", kXY);
  const uint32_t base = skOwned->AddEntity(sketch::Line{{0, 0}, {40, 0}});
  const uint32_t leg = skOwned->AddEntity(sketch::Line{{0, 0}, {30, 20}});
  const uint32_t close = skOwned->AddEntity(sketch::Line{{40, 0}, {30, 20}});
  using K = sketch::ConstraintKind;
  skOwned->constraints.push_back({K::Coincident, {leg, 0}, {base, 0}});
  skOwned->constraints.push_back({K::Coincident, {close, 0}, {base, 1}});
  skOwned->constraints.push_back({K::Coincident, {close, 1}, {leg, 1}});
  skOwned->constraints.push_back({K::Horizontal, {base, 0}});
  skOwned->constraints.push_back({K::Vertical, {close, 0}});
  sketch::Constraint angle{K::Angle, {base, 0}, {leg, 0}, 0.5};
  angle.valueExpr = "theta";
  skOwned->constraints.push_back(angle);
  doc.AddFeature(std::move(skOwned));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 5.0,
                                                  ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());

  const auto measured = [&] {
    REQUIRE(doc.GetBodies().size() == 1);
    const Body& b = doc.GetBodies()[0];
    ElementRef under, slope;
    for (const auto& [idx, name] : b.elementMap.names) {
      glm::dvec3 c, n, u;
      if (!b.shape.FacePlane(idx, c, n, u) || std::abs(n.z) > 0.5f)
        continue;
      if (n.y < -0.99f)
        under = ElementRef{b.createdBy, name}; // the base line's face
      else if (n.x < -0.01f)
        slope = ElementRef{b.createdBy, name}; // the leg's
    }
    REQUIRE(under.IsSet()); // still below: drawn above the base, kept there
    REQUIRE(slope.IsSet());
    const auto a = Measure::Angle(doc.GetBodies(), under, slope);
    REQUIRE(a.has_value());
    return a->degrees;
  };
  CHECK_THAT(measured(), Catch::Matchers::WithinAbs(150.0, 1e-4));
  doc.SetParameter("theta", "50");
  CHECK_THAT(measured(), Catch::Matchers::WithinAbs(130.0, 1e-4));
}
#endif

TEST_CASE("Expression-driven entity coordinates follow a parameter through "
          "regeneration",
          "[variables][exprs]") {
  // Decision 2A: a circle whose radius (and center) are *entity* expressions,
  // consumed by an extrude — the parameter edit must ripple through the
  // sketch geometry into the downstream solid, which requires the exprs to
  // be hash-visible to the regen cache (a cache hit on the stale sketch
  // would freeze the volume).
  Document doc;
  doc.SetParameter("bore", "6");
  doc.SetParameter("off", "bore + 4");

  auto skOwned = std::make_unique<SketchFeature>("Sketch1", kXY);
  const uint32_t circleId = skOwned->AddEntity(sketch::Circle{{0, 0}, 1.0});
  skOwned->entityExprs[circleId] = {{"r", "bore / 2"}, {"cx", "off"}};
  doc.AddFeature(std::move(skOwned));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 2.0,
                                                  ExtrudeMode::NewBody));
  doc.Regenerate();

  auto* sk = dynamic_cast<SketchFeature*>(doc.GetFeature(0));
  REQUIRE(sk != nullptr);
  const auto circle = [&] {
    return std::get<sketch::Circle>(sk->entities[sk->IndexOfEntity(circleId)]);
  };
  CHECK_THAT(circle().radius, WithinRel(3.0, 1e-9));
  CHECK_THAT(static_cast<double>(circle().center.x), WithinRel(10.0, 1e-6));
  REQUIRE(doc.GetBodies().size() == 1);
  const double pi = 3.14159265358979323846;
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(pi * 9.0 * 2.0, 1e-4));

  // The ripple: edit the parameter, the coordinate AND the solid follow —
  // through the incremental-regeneration cache.
  doc.SetParameter("bore", "10");
  CHECK_THAT(circle().radius, WithinRel(5.0, 1e-9));
  CHECK_THAT(circle().center.x, WithinRel(14.0f, 1e-6f));
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(pi * 25.0 * 2.0, 1e-4));

  // A no-change regeneration is stable (cache hit keeps the same geometry).
  doc.Regenerate();
  CHECK_THAT(circle().radius, WithinRel(5.0, 1e-9));
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(pi * 25.0 * 2.0, 1e-4));

  // Entity exprs are visible to reference tracking (also via VisitExprs):
  // deleting a referenced parameter is refused, renaming rewrites the expr.
  std::vector<std::string> refs;
  CHECK_FALSE(doc.RemoveParameter("off", &refs));
  CHECK_FALSE(refs.empty());
  REQUIRE(doc.RenameParameter("off", "lobe_off"));
  CHECK(sk->entityExprs[circleId]["cx"] == "lobe_off");
  CHECK_THAT(circle().center.x, WithinRel(14.0f, 1e-6f));
}

// A spline's poles take expressions like a line's endpoints do, so an outline
// drawn as a spline scales with the variable that sizes the rest of the part
// instead of staying the shape it was drawn at.
TEST_CASE("Expression-driven spline poles follow a parameter",
          "[variables][exprs]") {
  Document doc;
  doc.SetParameter("s", "1");
  auto skOwned = std::make_unique<SketchFeature>("Outline", kXY);
  sketch::BSpline bs;
  bs.poles = {{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  const uint32_t id = skOwned->AddEntity(bs);
  auto& ex = skOwned->entityExprs[id];
  const std::vector<std::pair<float, float>> unit = {
      {0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}};
  for (size_t k = 0; k < unit.size(); k++) {
    ex["p" + std::to_string(k) + "x"] = std::to_string(unit[k].first) + " * s";
    ex["p" + std::to_string(k) + "y"] = std::to_string(unit[k].second) + " * s";
  }
  doc.AddFeature(std::move(skOwned));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Pad", sketchId, 2.0,
                                                  ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const double v1 = doc.GetBodies()[0].shape.Volume();

  doc.SetParameter("s", "2");
  auto* sk = dynamic_cast<SketchFeature*>(doc.GetFeature(0));
  REQUIRE(sk != nullptr);
  const auto& moved =
      std::get<sketch::BSpline>(sk->entities[sk->IndexOfEntity(id)]);
  CHECK_THAT(moved.poles[2].x, WithinRel(20.0f, 1e-6f));
  CHECK_THAT(moved.poles[3].y, WithinRel(20.0f, 1e-6f));
  // Twice the size in the plane, the same depth: four times the volume.
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(4.0 * v1, 1e-4));

  CHECK_FALSE(sketch::PoleField("px").has_value());
  CHECK_FALSE(sketch::PoleField("r").has_value());
  CHECK(sketch::PoleField("p12y") == std::pair<size_t, bool>{12, false});
}

// --- Project-wide variables (Phase V) ----------------------------------------

TEST_CASE("A project symbol table drives features in two documents",
          "[variables][project]") {
  // Simulates AppState's project scope: one SymbolTable injected into two
  // Documents. A part-local variable of the same name shadows the project one.
  SymbolTable project;
  project["bore"] = 6.0;

  Document axle;
  axle.SetProjectSymbols(&project);
  ExtrudeFeature* axleExt = MakeExtrudedRect(axle, 1.0);
  axleExt->distance.expr = "bore"; // resolves from the project scope
  axle.Regenerate();
  CHECK_THAT(axleExt->distance, WithinRel(6.0));
  CHECK(axleExt->GetError().empty());

  Document wheel;
  wheel.SetProjectSymbols(&project);
  ExtrudeFeature* wheelExt = MakeExtrudedRect(wheel, 1.0);
  wheelExt->distance.expr = "bore * 2";
  wheel.Regenerate();
  CHECK_THAT(wheelExt->distance, WithinRel(12.0));

  // A part-local variable named `bore` shadows the project value in THAT doc.
  wheel.SetParameter("bore", "100");
  CHECK_THAT(wheelExt->distance, WithinRel(200.0));
  // The other document, sharing only the project scope, is unaffected.
  axle.Regenerate();
  CHECK_THAT(axleExt->distance, WithinRel(6.0));

  // Editing the project value ripples into every non-shadowing document on its
  // next regenerate (the regen cache invalidates: the baked value changed).
  project["bore"] = 10.0;
  axle.Regenerate();
  CHECK_THAT(axleExt->distance, WithinRel(10.0));
  wheel.Regenerate();
  CHECK_THAT(wheelExt->distance, WithinRel(200.0)); // still shadowed
}

TEST_CASE("An unknown variable is a loud feature error, not a silent literal",
          "[variables][project]") {
  // Fail-loud: a feature expression whose variable resolves in NEITHER scope
  // must error, not silently keep drilling the literal twin (the 1 mm hole).
  Document doc;
  ExtrudeFeature* ext = MakeExtrudedRect(doc, 5.0);
  ext->distance.expr = "bore"; // never defined anywhere
  doc.Regenerate();

  // The literal is kept as the RENDERED fallback (5.0), but the error is set.
  CHECK_THAT(ext->distance, WithinRel(5.0));
  REQUIRE_FALSE(ext->GetError().empty());
  CHECK(ext->GetError().find("unknown variable") != std::string::npos);
  CHECK(ext->GetError().find("bore") != std::string::npos);

  // Defining it (as a project var) clears the error and drives the geometry.
  SymbolTable project;
  project["bore"] = 3.0;
  doc.SetProjectSymbols(&project);
  doc.Regenerate();
  CHECK(ext->GetError().empty());
  CHECK_THAT(ext->distance, WithinRel(3.0));
}

TEST_CASE("A project-value change invalidates the regen cache across a part",
          "[variables][project]") {
  SymbolTable project;
  project["h"] = 2.0;
  Document doc;
  doc.SetProjectSymbols(&project);
  ExtrudeFeature* ext = MakeExtrudedRect(doc, 1.0);
  ext->distance.expr = "h";
  doc.Regenerate();
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(8.0 * 2.0, 1e-6));

  // No local edit, only the shared project value moved: the extrude must
  // re-execute (its baked distance changed), not serve a stale cached body.
  project["h"] = 7.0;
  doc.Regenerate();
  CHECK_THAT(ext->distance, WithinRel(7.0));
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(8.0 * 7.0, 1e-6));
}

TEST_CASE("EvaluateParameterTable overlays a base scope, shadowed by locals",
          "[variables][project]") {
  SymbolTable project;
  project["a"] = 3.0;
  project["b"] = 4.0;

  std::vector<Parameter> local = {
      {"c", "a + b", "", 0.0, {}},
      {"a", "10", "", 0.0, {}}}; // shadows project a
  SymbolTable out;
  EvaluateParameterTable(local, out, &project, {});

  CHECK_THAT(out.at("a"), WithinRel(10.0)); // local shadow wins
  CHECK_THAT(out.at("b"), WithinRel(4.0));  // inherited from project
  CHECK_THAT(out.at("c"), WithinRel(14.0)); // 10 (local a) + 4 (project b)
}

// --- Commands
// -----------------------------------------------------------------

TEST_CASE("Set/delete/rename variable commands undo and redo", "[variables]") {
  Document doc;
  CommandStack stack;

  REQUIRE(
      stack.Execute(std::make_unique<SetVariableCommand>("width", "20"), doc));
  CHECK_THAT(doc.FindParameter("width")->value, WithinRel(20.0));

  // Redefine, then undo back to the first definition.
  REQUIRE(
      stack.Execute(std::make_unique<SetVariableCommand>("width", "30"), doc));
  stack.Undo(doc);
  CHECK_THAT(doc.FindParameter("width")->value, WithinRel(20.0));
  stack.Redo(doc);
  CHECK_THAT(doc.FindParameter("width")->value, WithinRel(30.0));

  // Undo of the original add removes the parameter entirely.
  stack.Undo(doc);
  stack.Undo(doc);
  CHECK(doc.FindParameter("width") == nullptr);

  // Rename rewrites referencing expressions (and undoes cleanly).
  doc.SetParameter("width", "20");
  doc.SetParameter("length", "width * 2");
  REQUIRE(stack.Execute(std::make_unique<RenameVariableCommand>("width", "w"),
                        doc));
  CHECK(doc.FindParameter("width") == nullptr);
  CHECK(doc.FindParameter("length")->expression == "w * 2");
  stack.Undo(doc);
  CHECK(doc.FindParameter("length")->expression == "width * 2");

  // Deleting a referenced parameter is refused.
  CHECK_FALSE(
      stack.Execute(std::make_unique<DeleteVariableCommand>("width"), doc));
  CHECK(doc.FindParameter("width") != nullptr);

  // Unreferenced parameters delete fine and undo restores them.
  doc.SetParameter("orphan", "1");
  REQUIRE(
      stack.Execute(std::make_unique<DeleteVariableCommand>("orphan"), doc));
  CHECK(doc.FindParameter("orphan") == nullptr);
  stack.Undo(doc);
  CHECK(doc.FindParameter("orphan") != nullptr);
}

TEST_CASE("Rename rewrites feature expressions", "[variables]") {
  Document doc;
  doc.SetParameter("depth", "3");
  ExtrudeFeature* ext = MakeExtrudedRect(doc, 1.0);
  ext->distance.expr = "depth + 1";
  doc.Regenerate();
  CHECK_THAT(ext->distance, WithinRel(4.0));

  REQUIRE(doc.RenameParameter("depth", "h"));
  CHECK(ext->distance.expr == "h + 1");
  CHECK_THAT(ext->distance, WithinRel(4.0));

  // And deletion is refused while the feature references it.
  std::vector<std::string> refs;
  CHECK_FALSE(doc.RemoveParameter("h", &refs));
  REQUIRE(refs.size() == 1);
  CHECK(refs[0] == "feature 'Extrude1'");
}

TEST_CASE("Rename reaches a configuration's overrides", "[variables]") {
  Document doc;
  doc.SetParameter("pull", "100");
  doc.SetParameter("depth", "3");
  Configuration& added = doc.AddConfiguration("Heavy");
  Configuration cfg = added;
  cfg.parameterOverrides = {{"depth", "pull / 10"}};
  REQUIRE(doc.ReplaceConfiguration(cfg));

  CommandStack stack;
  REQUIRE(stack.Execute(
      std::make_unique<RenameVariableCommand>("pull", "force"), doc));
  REQUIRE(doc.RenameParameter("depth", "h"));
  // The override follows the variable it overrides, and the text it reads.
  const Configuration* heavy = doc.FindConfiguration(cfg.id);
  REQUIRE(heavy != nullptr);
  REQUIRE(heavy->parameterOverrides.size() == 1);
  CHECK(heavy->parameterOverrides[0].first == "h");
  CHECK(heavy->parameterOverrides[0].second == "force / 10");
  // ...and still applies: h is 100 / 10 under it.
  REQUIRE(doc.SetActiveConfiguration(cfg.id));
  CHECK_THAT(doc.Symbols().at("h"), WithinRel(10.0));
  REQUIRE(doc.SetActiveConfiguration(0));
  // A study reads a part's variables from a simulation of it:
  // tests/test_sim_project.cpp, "A variable renamed or deleted looks inside
  // every simulation".
}

TEST_CASE("A variable a configuration's override reads cannot be deleted",
          "[variables]") {
  Document doc;
  doc.SetParameter("pull", "100");
  doc.SetParameter("depth", "3");
  Configuration cfg = doc.AddConfiguration("Heavy");
  cfg.parameterOverrides = {{"depth", "pull / 10"}};
  REQUIRE(doc.ReplaceConfiguration(cfg));
  // Nothing but the override reads `pull`.
  std::vector<std::string> refs;
  CHECK_FALSE(doc.RemoveParameter("pull", &refs));
  REQUIRE(refs.size() == 1);
  CHECK(refs[0] == "configuration 'Heavy' (its override of 'depth')");
  CHECK(doc.FindParameter("pull") != nullptr);

  // A project variable the same: refused, naming the part's configuration.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  REQUIRE(ui::SetProjectVariable(state, "pull", "100", ""));
  state.document->SetParameter("depth", "3");
  Configuration pc = state.document->AddConfiguration("Heavy");
  pc.parameterOverrides = {{"depth", "pull / 10"}};
  REQUIRE(state.document->ReplaceConfiguration(pc));
  refs.clear();
  CHECK_FALSE(ui::RemoveProjectVariable(state, "pull", &refs));
  CHECK(std::find(refs.begin(), refs.end(),
                  "Part 1: configuration 'Heavy' (its override of 'depth')") !=
        refs.end());
}

TEST_CASE("A project variable edit regenerates only the parts that read it",
          "[variables]") {
  // Every part regenerating moved every part's Version, which is what the
  // assembly's tessellation cache keys on: editing a variable nothing read
  // re-meshed a whole car
  // (docs/variables/README.md#editing-a-project-variable).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  REQUIRE(ui::SetProjectVariable(state, "len", "5", ""));
  REQUIRE(ui::SetProjectVariable(state, "other", "1", ""));
  ExtrudeFeature* reader = MakeExtrudedRect(*state.document, 1.0);
  reader->distance.expr = "len";
  state.document->Regenerate();
  Document* readerDoc = state.document.get();
  ui::AddPart(state, "Bystander");
  Document* bystander = state.document.get();
  REQUIRE(bystander != readerDoc);
  MakeExtrudedRect(*bystander, 2.0);
  bystander->Regenerate();

  const uint64_t readerBefore = readerDoc->Version();
  const uint64_t bystanderBefore = bystander->Version();
  REQUIRE(ui::SetProjectVariable(state, "other", "2", ""));
  CHECK(readerDoc->Version() == readerBefore);
  CHECK(bystander->Version() == bystanderBefore);

  REQUIRE(ui::SetProjectVariable(state, "len", "7", ""));
  CHECK(readerDoc->Version() != readerBefore);
  CHECK(bystander->Version() == bystanderBefore);
  REQUIRE(readerDoc->GetBodies().size() == 1);
  CHECK_THAT(readerDoc->GetBodies()[0].shape.Volume(),
             WithinRel(8.0 * 7.0, 1e-6));

  // A new variable a part already named (and failed on) is a value that
  // moved for that part.
  ExtrudeFeature* waiting = MakeExtrudedRect(*bystander, 1.0);
  waiting->distance.expr = "later";
  bystander->Regenerate();
  const uint64_t waitingBefore = bystander->Version();
  REQUIRE(ui::SetProjectVariable(state, "later", "3", ""));
  CHECK(bystander->Version() != waitingBefore);
}

// --- Serialization
// -------------------------------------------------------------

TEST_CASE("Parameters and expressions round-trip through save/load",
          "[variables]") {
  const fs::path path = fs::temp_directory_path() / "designer_vars_test.json";

  {
    Document doc;
    doc.SetParameter("width", "20", "overall width");
    doc.SetParameter("depth", "width / 4");
    ExtrudeFeature* ext = MakeExtrudedRect(doc, 1.0);
    ext->distance.expr = "depth";
    doc.Regenerate();
    CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(8.0 * 5.0, 1e-6));
    REQUIRE(testio::Save(doc, path.string()));
  }

  std::string error;
  const auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  REQUIRE(loaded->GetParameters().size() == 2);
  CHECK(loaded->FindParameter("width")->comment == "overall width");
  CHECK_THAT(loaded->FindParameter("depth")->value, WithinRel(5.0));

  const auto* ext = dynamic_cast<ExtrudeFeature*>(loaded->GetFeature(1));
  REQUIRE(ext != nullptr);
  CHECK(ext->distance.expr == "depth");
  CHECK_THAT(ext->distance, WithinRel(5.0));
  REQUIRE(loaded->GetBodies().size() == 1);
  CHECK_THAT(loaded->GetBodies()[0].shape.Volume(), WithinRel(8.0 * 5.0, 1e-6));

  fs::remove(path);
}

TEST_CASE("Documents without parameters load unchanged", "[variables]") {
  const fs::path path = fs::temp_directory_path() / "designer_novars_test.json";
  {
    Document doc;
    MakeExtrudedRect(doc, 2.0);
    REQUIRE(testio::Save(doc, path.string()));
  }
  const auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  CHECK(loaded->GetParameters().empty());
  REQUIRE(loaded->GetBodies().size() == 1);
  CHECK_THAT(loaded->GetBodies()[0].shape.Volume(), WithinRel(16.0, 1e-6));
  fs::remove(path);
}

// A document may hold an expression that does not parse; the RPC refuses
// one (FeatureFromJsonNamed), but a FILE with one must still open, the
// feature that holds it marked broken with the parse error and the rest of
// the part built (docs/variables/README.md#numbers-that-are-expressions).
TEST_CASE("A file with an expression that does not parse opens, that feature "
          "broken",
          "[variables]") {
  const fs::path path =
      fs::temp_directory_path() / "lobole_unreadable_expr.json";
  {
    Document doc;
    doc.SetParameter("len", "40");
    auto bad =
        std::make_unique<BoxFeature>("Bad", glm::vec3(0.0f), 10.0, 10.0, 10.0);
    bad->width.expr = "len";
    doc.AddFeature(std::move(bad));
    doc.AddFeature(std::make_unique<BoxFeature>(
        "Good", glm::vec3(50.0f, 0.0f, 0.0f), 5.0, 5.0, 5.0));
    REQUIRE(testio::Save(doc, path.string()));
  }
  std::string text;
  {
    std::ifstream in(path);
    text.assign(std::istreambuf_iterator<char>(in), {});
  }
  const std::string from = "\"width_expr\": \"len\"";
  const size_t at = text.find(from);
  REQUIRE(at != std::string::npos);
  text.replace(at, from.size(), "\"width_expr\": \"len *\"");
  {
    std::ofstream out(path);
    out << text;
  }
  const auto loaded = testio::Load(path.string());
  REQUIRE(loaded != nullptr);
  REQUIRE(loaded->FeatureCount() == 2);
  const Feature* bad = loaded->GetFeature(0);
  CHECK(!bad->GetError().empty());
  CHECK(static_cast<const BoxFeature*>(bad)->width.expr == "len *");
  CHECK(loaded->GetFeature(1)->GetError().empty());
  CHECK(!loaded->GetBodies().empty()); // the good box built
  // And it writes back what it read: the text is kept, not dropped.
  REQUIRE(testio::Save(*loaded, path.string()));
  const auto again = testio::Load(path.string());
  REQUIRE(again != nullptr);
  CHECK(static_cast<const BoxFeature*>(again->GetFeature(0))->width.expr ==
        "len *");
  fs::remove(path);
}

TEST_CASE("SyncProjectScope keeps untouched parts clean, un-dirtied and cached "
          "for rendering",
          "[variables][autosave]") {
  const fs::path dir = fs::temp_directory_path() /
                       ("designer_var_scope_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);

  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state); // slot 0: Part A
  ui::SetProjectVariable(state, "h_a", "10", "");
  ui::SetProjectVariable(state, "h_c", "2", "");
  Document* partA = ui::SlotDoc(state, 0);
  REQUIRE(partA != nullptr);
  ExtrudeFeature* extA = MakeExtrudedRect(*partA, 10.0);
  extA->distance.expr = "h_a";
  partA->SetProjectSymbols(&state.projectSymbols);
  partA->SetProjectParameters(&state.projectParameters);
  REQUIRE(partA->Regenerate());

  const size_t idxB = ui::AddPart(state, "Part B"); // slot 1: literal only
  Document* partB = ui::SlotDoc(state, idxB);
  REQUIRE(partB != nullptr);
  MakeExtrudedRect(*partB, 20.0);
  REQUIRE(partB->Regenerate());

  // slot 2: reads h_c inside max(10, h_c) so changing 2 -> 3 keeps geometry
  // and chain hash identical.
  const size_t idxC = ui::AddPart(state, "Part C");
  Document* partC = ui::SlotDoc(state, idxC);
  REQUIRE(partC != nullptr);
  ExtrudeFeature* extC = MakeExtrudedRect(*partC, 10.0);
  extC->distance.expr = "max(10, h_c)";
  partC->SetProjectSymbols(&state.projectSymbols);
  partC->SetProjectParameters(&state.projectParameters);
  REQUIRE(partC->Regenerate());

  const size_t idxAsm = ui::AddAssembly(state, "Asm");
  ui::SetActivePart(state, idxAsm);
  REQUIRE(state.assembly != nullptr);
  {
    Occurrence oA;
    oA.name = "A";
    oA.partId = state.parts[0].id;
    oA.fixed = true;
    state.assembly->AddOccurrence(oA);
    Occurrence oB;
    oB.name = "B";
    oB.partId = state.parts[idxB].id;
    oB.fixed = true;
    oB.position = {50, 0, 0};
    state.assembly->AddOccurrence(oB);
  }

  const std::string projPath = (dir / "proj.lob").string();
  ui::MarkProjectSaved(state, projPath, "init");
  REQUIRE_FALSE(ui::ProjectDirty(state));

  // Seed render cache entries for both placed parts and mark viewport current.
  state.partRenderCache = std::make_shared<ui::PartRenderCacheStore>();
  ui::PartRenderKey keyA{state.parts[0].id, 0};
  ui::PartRenderKey keyB{state.parts[idxB].id, 0};
  state.partRenderCache->parts[keyA].docVersion = ui::PartStamp(*partA);
  state.partRenderCache->parts[keyB].docVersion = ui::PartStamp(*partB);
  state.gpu.syncedDocumentVersion = state.assembly->Version();

  Autosaver saver(1.0);
  saver.Prime(0.0);

  const uint64_t verA0 = partA->Version();
  const uint64_t verB0 = partB->Version();
  const uint64_t verC0 = partC->Version();
  const uint64_t stampA0 = partA->SaveStamp();
  const uint64_t stampB0 = partB->SaveStamp();
  const uint64_t stampC0 = partC->SaveStamp();
  const uint64_t verAsm0 = state.assembly->Version();
  const uint64_t stampAsm0 = state.assembly->SaveStamp();

  // 1. Adding an unread variable leaves versions, save stamps, render cache,
  // and syncedDocumentVersion completely intact.
  REQUIRE(ui::SetProjectVariable(state, "unread_var", "42", ""));
  CHECK(partA->Version() == verA0);
  CHECK(partB->Version() == verB0);
  CHECK(partC->Version() == verC0);
  CHECK(partA->SaveStamp() == stampA0);
  CHECK(partB->SaveStamp() == stampB0);
  CHECK(partC->SaveStamp() == stampC0);
  CHECK(state.assembly->Version() == verAsm0);
  CHECK(state.assembly->SaveStamp() == stampAsm0);
  CHECK(state.gpu.syncedDocumentVersion == state.assembly->Version());
  CHECK(ui::AutosaveProject(state, saver, 10.0) == 0);

  // 2. Editing h_c (2 -> 3) in max(10, h_c) moves nothing on Part C, so Part C
  // keeps its Version(), SaveStamp(), and clean autosave status.
  REQUIRE(ui::SetProjectVariable(state, "h_c", "3", ""));
  CHECK(partC->Version() == verC0);
  CHECK(partC->SaveStamp() == stampC0);
  CHECK(state.gpu.syncedDocumentVersion == state.assembly->Version());
  CHECK(ui::AutosaveProject(state, saver, 20.0) == 0);

  // 3. Full-scope sync (All parts) with no effective changes keeps every
  // part's version, save stamp, and active render sync intact.
  ui::SyncProjectScope(state);
  CHECK(partA->Version() == verA0);
  CHECK(partB->Version() == verB0);
  CHECK(partC->Version() == verC0);
  CHECK(partA->SaveStamp() == stampA0);
  CHECK(partB->SaveStamp() == stampB0);
  CHECK(partC->SaveStamp() == stampC0);
  CHECK(state.gpu.syncedDocumentVersion == state.assembly->Version());
  CHECK(ui::AutosaveProject(state, saver, 30.0) == 0);

  // 4. Editing h_a reaches ONLY Part A (and moves Asm's render version); Part B
  // & C stay clean, Part B's PartStamp matches its render cache, and autosave
  // writes ONLY Part A.
  REQUIRE(ui::SetProjectVariable(state, "h_a", "25", ""));
  CHECK(partA->Version() != verA0);
  CHECK(partA->SaveStamp() != stampA0);
  CHECK(partB->Version() == verB0);
  CHECK(partB->SaveStamp() == stampB0);
  CHECK(partC->Version() == verC0);
  CHECK(partC->SaveStamp() == stampC0);
  CHECK(state.assembly->Version() != verAsm0);
  CHECK(state.partRenderCache->parts[keyB].docVersion == ui::PartStamp(*partB));
  CHECK(state.partRenderCache->parts[keyA].docVersion != ui::PartStamp(*partA));
  CHECK(ui::AutosaveProject(state, saver, 40.0) == 1);
  CHECK_FALSE(saver.NeedsSave(state.parts[idxB].id, partB->InstanceId(),
                              partB->SaveStamp(),
                              state.parts[idxB].lastSavedVersion));
  CHECK_FALSE(saver.NeedsSave(state.parts[idxC].id, partC->InstanceId(),
                              partC->SaveStamp(),
                              state.parts[idxC].lastSavedVersion));

  fs::remove_all(dir);
}

TEST_CASE("InspectFrameOriginBinding classifies bare variables, expressions, "
          "and literals",
          "[variables][skeleton]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  REQUIRE(ui::SetProjectVariables(state, {{"pt_x", "10", std::nullopt},
                                          {"pt_y", "20", std::nullopt},
                                          {"pt_z", "30", std::nullopt}}));
  Document* doc = state.document.get();
  REQUIRE(doc != nullptr);
  doc->SetParameter("local_y", "40", "");
  doc->SetProjectSymbols(&state.projectSymbols);
  doc->SetProjectParameters(&state.projectParameters);

  auto addFrame = [&](const char* name, FrameKind kind,
                      const std::array<std::string, 3>& exprs) {
    auto fr = std::make_unique<FrameFeature>(name, kind);
    FrameFeature* raw = fr.get();
    if (kind == FrameKind::Explicit) {
      fr->originExpr[0] = exprs[0];
      fr->originExpr[1] = exprs[1];
      fr->originExpr[2] = exprs[2];
    } else if (kind == FrameKind::Through) {
      fr->throughOrigin = {0, glm::dvec3(0.0), exprs};
    }
    doc->AddFeature(std::move(fr));
    const uint64_t id = raw->GetId();
    REQUIRE(doc->Regenerate());
    return dynamic_cast<const FrameFeature*>(doc->FindFeatureById(id));
  };

  // All bare variables (project + local).
  const FrameFeature* bare =
      addFrame("Bare", FrameKind::Explicit, {"pt_x", "local_y", "pt_z"});
  REQUIRE(bare != nullptr);
  {
    const ui::FrameGizmoBinding b =
        ui::InspectFrameOriginBinding(state, *doc, *bare);
    CHECK(b.eligible);
    CHECK(b.axes[0].unlocked);
    CHECK(b.axes[0].isProject);
    CHECK(b.axes[0].varName == "pt_x");
    CHECK(b.axes[1].unlocked);
    CHECK_FALSE(b.axes[1].isProject);
    CHECK(b.axes[1].varName == "local_y");
    CHECK(b.axes[2].unlocked);
    CHECK(b.axes[2].isProject);
    CHECK(b.origin.x == 10.0);
    CHECK(b.origin.y == 40.0);
    CHECK(b.origin.z == 30.0);
  }

  // Compound expression on Y, constant literal on Z -> only X unlocked, reasons
  // populated on Y and Z.
  const FrameFeature* mixed =
      addFrame("Mixed", FrameKind::Explicit, {"pt_x", "pt_y + 15", "25"});
  REQUIRE(mixed != nullptr);
  {
    const ui::FrameGizmoBinding b =
        ui::InspectFrameOriginBinding(state, *doc, *mixed);
    CHECK(b.eligible);
    CHECK(b.axes[0].unlocked);
    CHECK_FALSE(b.axes[1].unlocked);
    CHECK(b.axes[1].lockReason.find("not a bare variable name") !=
          std::string::npos);
    CHECK_FALSE(b.axes[2].unlocked);
    CHECK(b.axes[2].lockReason.find("constant literal") != std::string::npos);
  }

  // Literal-only Frame is ineligible in a normal part, eligible (all locked) in
  // a reference skeleton part.
  const FrameFeature* lit = addFrame("Lit", FrameKind::Explicit, {"", "", ""});
  REQUIRE(lit != nullptr);
  CHECK_FALSE(ui::InspectFrameOriginBinding(state, *doc, *lit).eligible);
  doc->SetReference(true);
  {
    const ui::FrameGizmoBinding b =
        ui::InspectFrameOriginBinding(state, *doc, *lit);
    CHECK(b.eligible);
    for (int i = 0; i < 3; i++) {
      CHECK_FALSE(b.axes[i].unlocked);
      CHECK(b.axes[i].lockReason.find("constant literal") != std::string::npos);
    }
  }

  // Offset / FromElement / Through-on-Frame are ineligible; Through at raw
  // coordinates binds its origin expressions.
  const FrameFeature* off = addFrame("Off", FrameKind::Offset, {"", "", ""});
  REQUIRE(off != nullptr);
  CHECK_FALSE(ui::InspectFrameOriginBinding(state, *doc, *off).eligible);

  const FrameFeature* thr =
      addFrame("Thr", FrameKind::Through, {"pt_x", "pt_y", "pt_z"});
  REQUIRE(thr != nullptr);
  CHECK(ui::InspectFrameOriginBinding(state, *doc, *thr).eligible);
}

TEST_CASE("SetProjectVariables and CommitFrameVarUpdates write one undo step "
          "and incrementally sync once",
          "[variables][skeleton]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state); // slot 0: skeleton reading pt_x/y/z
  Document* skel = ui::SlotDoc(state, 0);
  REQUIRE(skel != nullptr);
  skel->SetReference(true);
  REQUIRE(ui::SetProjectVariables(state, {{"pt_x", "10", "X hardpoint"},
                                          {"pt_y", "20", "Y hardpoint"},
                                          {"pt_z", "30", "Z hardpoint"},
                                          {"unrelated", "50", ""}}));
  auto fr = std::make_unique<FrameFeature>("Mount", FrameKind::Explicit);
  FrameFeature* mountRaw = fr.get();
  fr->originExpr[0] = "pt_x";
  fr->originExpr[1] = "pt_y";
  fr->originExpr[2] = "pt_z";
  skel->AddFeature(std::move(fr));
  const uint64_t fid = mountRaw->GetId();
  skel->SetProjectSymbols(&state.projectSymbols);
  skel->SetProjectParameters(&state.projectParameters);
  REQUIRE(skel->Regenerate());

  const size_t idxOther = ui::AddPart(state, "Other");
  Document* other = ui::SlotDoc(state, idxOther);
  REQUIRE(other != nullptr);
  ExtrudeFeature* extOther = MakeExtrudedRect(*other, 50.0);
  extOther->distance.expr = "unrelated";
  other->SetProjectSymbols(&state.projectSymbols);
  other->SetProjectParameters(&state.projectParameters);
  REQUIRE(other->Regenerate());
  const uint64_t otherVer0 = other->Version();
  const size_t undoBefore = state.projectVarHistory.undo.size();

  REQUIRE(ui::CommitFrameVarUpdates(
      state, 0, {{"pt_x", "105"}, {"pt_y", "220"}, {"pt_z", "330"}}));
  CHECK(state.projectVarHistory.undo.size() == undoBefore + 1);
  const auto* mount =
      dynamic_cast<const FrameFeature*>(skel->FindFeatureById(fid));
  REQUIRE(mount != nullptr);
  CHECK_THAT(mount->Origin().x, WithinRel(105.0, 1e-6));
  CHECK_THAT(mount->Origin().y, WithinRel(220.0, 1e-6));
  CHECK_THAT(mount->Origin().z, WithinRel(330.0, 1e-6));
  // Existing comments preserved and unrelated part untouched.
  CHECK(ui::FindProjectParameter(state, "pt_x")->comment == "X hardpoint");
  CHECK(other->Version() == otherVer0);

  // One global undo restores all three coordinates together.
  ui::GlobalUndo(state);
  mount = dynamic_cast<const FrameFeature*>(skel->FindFeatureById(fid));
  CHECK_THAT(mount->Origin().x, WithinRel(10.0, 1e-6));
  CHECK_THAT(mount->Origin().y, WithinRel(20.0, 1e-6));
  CHECK_THAT(mount->Origin().z, WithinRel(30.0, 1e-6));

  ui::GlobalRedo(state);
  mount = dynamic_cast<const FrameFeature*>(skel->FindFeatureById(fid));
  CHECK_THAT(mount->Origin().x, WithinRel(105.0, 1e-6));

  // Part-local batch commit also lands as one CommandStack step.
  ui::SetActivePart(state, 0);
  skel = state.document.get();
  skel->SetParameter("loc_x", "1", "");
  skel->SetParameter("loc_z", "2", "");
  const size_t cmdUndo0 = state.commands->UndoDepth();
  REQUIRE(
      ui::CommitFrameVarUpdates(state, 0, {{"loc_x", "11"}, {"loc_z", "22"}}));
  CHECK(state.commands->UndoDepth() == cmdUndo0 + 1);
  CHECK_THAT(skel->FindParameter("loc_x")->value, WithinRel(11.0, 1e-6));
  CHECK_THAT(skel->FindParameter("loc_z")->value, WithinRel(22.0, 1e-6));
  ui::GlobalUndo(state);
  CHECK_THAT(skel->FindParameter("loc_x")->value, WithinRel(1.0, 1e-6));
  CHECK_THAT(skel->FindParameter("loc_z")->value, WithinRel(2.0, 1e-6));
}

// A drag writes a number into the variable a coordinate names: an axis
// whose variable is itself an expression, or that a configuration the Frame
// is shown in overrides, is locked with its reason, never overwritten.
TEST_CASE("A Frame axis is locked on a derived or configured variable",
          "[variables][skeleton]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  REQUIRE(ui::SetProjectVariables(state,
                                  {{"wheelbase", "1530", std::nullopt},
                                   {"hp_x", "wheelbase/2 + 10", std::nullopt},
                                   {"hp_y", "250 mm", std::nullopt},
                                   {"hp_z", "2*100", std::nullopt}}));
  Document* doc = state.document.get();
  doc->SetProjectSymbols(&state.projectSymbols);
  doc->SetProjectParameters(&state.projectParameters);
  auto fr = std::make_unique<FrameFeature>("HP", FrameKind::Explicit);
  FrameFeature* raw = fr.get();
  fr->originExpr[0] = "hp_x";
  fr->originExpr[1] = "hp_y";
  fr->originExpr[2] = "hp_z";
  doc->AddFeature(std::move(fr));
  REQUIRE(doc->Regenerate());
  const auto* hp =
      dynamic_cast<const FrameFeature*>(doc->FindFeatureById(raw->GetId()));
  REQUIRE(hp != nullptr);

  ui::FrameGizmoBinding b = ui::InspectFrameOriginBinding(state, *doc, *hp);
  CHECK(b.eligible);
  CHECK_FALSE(b.axes[0].unlocked);
  CHECK_THAT(b.axes[0].lockReason,
             ContainsSubstring("'hp_x' is 'wheelbase/2 + 10'"));
  CHECK(b.axes[1].unlocked);       // a number with its unit is a number
  CHECK_FALSE(b.axes[2].unlocked); // `2*100` is a formula, however constant
  CHECK_THAT(b.axes[2].lockReason, ContainsSubstring("not a number"));

  // A configuration overriding hp_y: shown in it, the Y axis is locked and
  // names it; shown in the base, it is free again.
  Configuration& cfg = doc->AddConfiguration("Long");
  cfg.parameterOverrides.emplace_back("hp_y", "400");
  const uint64_t cfgId = cfg.id;
  REQUIRE(doc->SetActiveConfiguration(cfgId));
  b = ui::InspectFrameOriginBinding(state, *doc, *hp);
  CHECK_FALSE(b.axes[1].unlocked);
  CHECK_THAT(b.axes[1].lockReason,
             ContainsSubstring("configuration 'Long' overrides 'hp_y'"));
  b = ui::InspectFrameOriginBinding(state, *doc, *hp, nullptr);
  CHECK(b.axes[1].unlocked);
}

// A drag commits only to a variable that exists, and a part-local variable
// written from another tab undoes alone.
TEST_CASE("CommitFrameVarUpdates makes no variable and undoes only its own",
          "[variables][skeleton]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  Document* skel = state.document.get();
  skel->SetParameter("loc_x", "1", "");
  skel->SetParameter("loc_w", "5", "");
  const uint64_t skelId = state.parts[0].id;
  const size_t undo0 = state.projectVarHistory.undo.size();

  // Neither the part's nor the project's: refused, nothing made.
  CHECK_FALSE(ui::CommitFrameVarUpdates(state, skelId, {{"nowhere", "3"}}));
  CHECK(ui::FindProjectParameter(state, "nowhere") == nullptr);
  CHECK(skel->FindParameter("nowhere") == nullptr);
  CHECK(state.projectVarHistory.undo.size() == undo0);

  // Written from another tab (as an assembly's drag does).
  const size_t other = ui::AddPart(state, "Other");
  ui::SetActivePart(state, other);
  Document* live = ui::PartDocById(state, skelId);
  REQUIRE(live != nullptr);
  REQUIRE(ui::CommitFrameVarUpdates(state, skelId, {{"loc_x", "11"}}));
  CHECK_THAT(live->FindParameter("loc_x")->value, WithinRel(11.0, 1e-9));
  // A later edit to another of the part's variables, on its own stack.
  ui::SetActivePart(state, 0);
  skel = state.document.get();
  state.commands->Execute(
      std::make_unique<SetVariableCommand>("loc_w", "7", ""), *skel);
  ui::SetActivePart(state, other);
  // Undo the drag's entry: loc_x goes back, loc_w keeps its later edit.
  REQUIRE(ui::UndoProjectVars(state));
  live = ui::PartDocById(state, skelId);
  CHECK_THAT(live->FindParameter("loc_x")->value, WithinRel(1.0, 1e-9));
  CHECK_THAT(live->FindParameter("loc_w")->value, WithinRel(7.0, 1e-9));
  REQUIRE(ui::RedoProjectVars(state));
  live = ui::PartDocById(state, skelId);
  CHECK_THAT(live->FindParameter("loc_x")->value, WithinRel(11.0, 1e-9));
  CHECK_THAT(live->FindParameter("loc_w")->value, WithinRel(7.0, 1e-9));
}

TEST_CASE("Variables fold by prefix up to the last _x/_y/_z",
          "[variables][skeleton]") {
  std::string_view pfx;
  int ax = -1;
  CHECK(ui::ParseCoordVarName("hp_f_lca_f_x", pfx, ax));
  CHECK(pfx == "hp_f_lca_f");
  CHECK(ax == 0);
  CHECK(ui::ParseCoordVarName("a_x_b_y", pfx, ax));
  CHECK(pfx == "a_x_b");
  CHECK(ax == 1);
  CHECK(ui::ParseCoordVarName("a_y_z", pfx, ax));
  CHECK(pfx == "a_y");
  CHECK(ax == 2);
  CHECK_FALSE(ui::ParseCoordVarName("span", pfx, ax));
  CHECK_FALSE(ui::ParseCoordVarName("_x", pfx, ax));

  // 130 coordinate triples (390) + 10 scalars = 400 -> 130 point groups + 10.
  std::vector<std::pair<std::string, bool>> items;
  for (int i = 0; i < 130; i++) {
    const std::string p = "pt_" + std::to_string(i);
    items.emplace_back(p + "_x", true);
    items.emplace_back(p + "_y", true);
    items.emplace_back(p + "_z", true);
  }
  for (int i = 0; i < 8; i++)
    items.emplace_back("scalar_" + std::to_string(i), true);
  // Singleton _x stays unfolded; cross-scope same prefix never merges across.
  items.emplace_back("solo_x", true);
  items.emplace_back("pt_0_x", false); // local shadow solo -> unfolded scalar

  const auto folded = ui::FoldCoordinateVariables(items);
  int groups = 0;
  int scalars = 0;
  for (const auto& e : folded) {
    if (e.isGroup)
      groups++;
    else
      scalars++;
  }
  CHECK(groups == 130);
  CHECK(scalars == 10);
}
