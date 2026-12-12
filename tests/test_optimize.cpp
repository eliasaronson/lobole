// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Design optimization (docs/requirements/README.md#optimize), through the RPC
// handler on an AppState with no server: continuous Levenberg-Marquardt with
// multistarts, discrete exhaustive grid + lookup table columns, mixed pattern
// search, feasibility-first ranking, single-undo apply, and all refusals.

#include "core/Angles.h"
#include "core/Document.h"
#include "core/LookupTable.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Optimize.h"
#include "core/features/FrameFeature.h"
#include "remote/RemoteRequirements.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/VariableActions.h"

#include <glm/gtc/quaternion.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <chrono>
#include <cmath>

using Catch::Matchers::ContainsSubstring;
using nlohmann::json;

namespace {

struct App {
  ui::AppState state;
  App() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
  }
  json Call(const std::string& method, const json& params) {
    remote::RpcParams p{params};
    auto r = remote::HandleRequirementsRpc(state, method, p);
    REQUIRE(r.has_value());
    return *r;
  }
  std::string Refusal(const std::string& method, const json& params) {
    try {
      Call(method, params);
    } catch (const std::exception& e) {
      return e.what();
    }
    return "";
  }
  uint64_t PartId() const { return state.parts[state.activePart].id; }
};

void TwoVarBlock(App& app, double aVal = 10.0, double bVal = 10.0) {
  REQUIRE(ui::SetProjectVariable(app.state, "a", std::to_string(aVal), "mm"));
  REQUIRE(ui::SetProjectVariable(app.state, "b", std::to_string(bVal), "mm"));
  Document& doc = *app.state.document;
  auto box =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 10.0, 10.0, 10.0);
  box->width.expr = "a";
  box->depth.expr = "b";
  doc.AddFeature(std::move(box));
  REQUIRE(doc.GetBodies().size() == 1);
}

// A slider-crank whose crank length is the project variable `r` and whose
// rod length is `l` (each a Frame's origin expression, so the link moves
// when the variable does): ground, a crank on a revolute at the origin, a
// rod, and a slider on a slide along X, built with the crank at 90 degrees.
// Its motion study turns the crank 0..180 degrees, so the slider runs from
// r + l to l - r: a stroke of 2 r and a reach of r + l, in closed form.
// Two motion_value requirements read them: `stroke` (the slider's span) and
// `reach` (its farthest X), each within the bounds given.
struct Crank {
  uint64_t asmId = 0, study = 0, slider = 0, stroke = 0, reach = 0;
  uint64_t crankPart = 0, rodPart = 0;
};

uint64_t AddFrameAt(Document& d, const std::string& name, glm::dvec3 o,
                    glm::dvec3 z, const std::string& xExpr = {}) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = o[i];
  f->originExpr[0] = xExpr;
  f->zAxis = glm::normalize(z);
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  d.AddFeature(std::move(f));
  return d.GetFeature(static_cast<int>(d.FeatureCount() - 1))->GetId();
}

Crank SliderCrank(App& app, double r, double l, double strokeMin,
                  double strokeMax, double reachMin, double reachMax) {
  REQUIRE(ui::SetProjectVariable(app.state, "r", std::to_string(r), "mm"));
  REQUIRE(ui::SetProjectVariable(app.state, "l", std::to_string(l), "mm"));
  const glm::dvec3 z{0, 0, 1}, x{1, 0, 0};
  Crank c;
  const uint64_t groundPart = app.PartId();
  Document& ground = *app.state.document;
  const uint64_t gO = AddFrameAt(ground, "O", {0, 0, 0}, z);
  const uint64_t gRail = AddFrameAt(ground, "rail", {0, 0, 0}, x);
  REQUIRE(ground.Regenerate());

  const uint64_t crankPart = c.crankPart =
      app.state.parts[ui::AddPart(app.state, "Crank")].id;
  const uint64_t cO = AddFrameAt(*app.state.document, "O", {0, 0, 0}, z);
  const uint64_t cA = AddFrameAt(*app.state.document, "A", {r, 0, 0}, z, "r");
  REQUIRE(app.state.document->Regenerate());

  c.rodPart = app.state.parts[ui::AddPart(app.state, "Rod")].id;
  const uint64_t rA = AddFrameAt(*app.state.document, "A", {0, 0, 0}, z);
  const uint64_t rB = AddFrameAt(*app.state.document, "B", {l, 0, 0}, z, "l");
  REQUIRE(app.state.document->Regenerate());

  const uint64_t sliderPart =
      app.state.parts[ui::AddPart(app.state, "Slider")].id;
  const uint64_t sB = AddFrameAt(*app.state.document, "B", {0, 0, 0}, z);
  const uint64_t sRail = AddFrameAt(*app.state.document, "rail", {0, 0, 0}, x);
  REQUIRE(app.state.document->Regenerate());

  c.asmId = app.state.parts[ui::AddAssembly(app.state, "Mechanism")].id;
  AssemblyDocument& a = *app.state.assembly;
  const double s0 = std::sqrt(l * l - r * r);
  const double rodAngle = std::atan2(-r, s0);
  const double quarter = angles::ToRadians(90.0);
  const auto occ = [&](const char* name, uint64_t part, glm::dvec3 at,
                       double angle, bool fixed) {
    Occurrence o;
    o.name = name;
    o.partId = part;
    o.fixed = fixed;
    o.position = at;
    o.orientation = glm::angleAxis(angle, glm::dvec3(0, 0, 1));
    return a.AddOccurrence(std::move(o));
  };
  const uint64_t gOcc = occ("Ground", groundPart, {0, 0, 0}, 0.0, true);
  const uint64_t cOcc = occ("Crank", crankPart, {0, 0, 0}, quarter, false);
  const uint64_t rOcc = occ("Rod", c.rodPart, {0, r, 0}, rodAngle, false);
  c.slider = occ("Slider", sliderPart, {s0, 0, 0}, 0.0, false);
  const auto join = [&](const char* name, MateType type, uint64_t oa,
                        uint64_t fa, uint64_t ob, uint64_t fb, double rotation,
                        double offset) {
    Mate m;
    m.name = name;
    m.type = type;
    m.a.occurrenceId = oa;
    m.a.anchor.frameId = fa;
    m.b.occurrenceId = ob;
    m.b.anchor.frameId = fb;
    m.flipped = false;
    m.rotation = rotation;
    m.offset = offset;
    return a.AddMate(m);
  };
  const uint64_t crankMate =
      join("crank", MateType::Revolute, gOcc, gO, cOcc, cO, quarter, 0.0);
  join("pin", MateType::Revolute, cOcc, cA, rOcc, rA, rodAngle - quarter, 0.0);
  join("wrist", MateType::Revolute, rOcc, rB, c.slider, sB, -rodAngle, 0.0);
  join("slide", MateType::Slider, gOcc, gRail, c.slider, sRail, 0.0, s0);
  const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(app.state);
  std::string errors;
  for (const Mate& m : a.GetMates())
    errors += "'" + m.name + "': " + m.error + "; ";
  INFO(errors);
  REQUIRE(rep.erroredMates == 0);

  MotionStudy ms;
  ms.name = "Half turn";
  ms.driverMate = crankMate;
  ms.driverDof = MateDof::Rotation;
  ms.from = 0.0;
  ms.to = angles::ToRadians(180.0);
  ms.samples = 13;
  ms.checkClash = false;
  c.study = a.AddMotionStudy(std::move(ms));

  const auto require = [&](const char* name, const char* take, double lo,
                           double hi) {
    return app
        .Call("add_requirement",
              {{"name", name},
               {"measure",
                {{"kind", "motion_value"},
                 {"document", c.asmId},
                 {"study", c.study},
                 {"reading",
                  {{"quantity", "position"},
                   {"a", {{"occurrence", c.slider}, {"point_mm", {0, 0, 0}}}},
                   {"along", {1, 0, 0}}}},
                 {"take", take}}},
               {"bound", {{"kind", "within"}, {"min", lo}, {"max", hi}}}})
        .at("id")
        .get<uint64_t>();
  };
  c.stroke = require("stroke", "span", strokeMin, strokeMax);
  c.reach = require("reach", "max", reachMin, reachMax);
  return c;
}

const json* Reading(const json& requirements, uint64_t id) {
  for (const json& r : requirements)
    if (r.at("id").get<uint64_t>() == id)
      return &r;
  return nullptr;
}

const json* PointAt(const json& out, const std::string& name, double v) {
  for (const json& p : out.at("points"))
    if (std::abs(p.at("values").at(name).get<double>() - v) < 1e-9)
      return &p;
  return nullptr;
}

} // namespace

TEST_CASE("optimize lm satisfies bounds across multistarts and applies in one "
          "undo step",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 6.0, 6.0);

  // Target: a + b within [29.8, 30.2] (mid 30), a - b within [9.8, 10.2]
  // (mid 10) -> unique solution near a = 20, b = 10.
  const uint64_t rSum =
      app.Call("add_requirement",
               {{"name", "sum"},
                {"measure", {{"kind", "expression"}, {"expression", "a + b"}}},
                {"bound", {{"kind", "within"}, {"min", 29.8}, {"max", 30.2}}}})
          .at("id")
          .get<uint64_t>();
  const uint64_t rDiff =
      app.Call("add_requirement",
               {{"name", "diff"},
                {"measure", {{"kind", "expression"}, {"expression", "a - b"}}},
                {"bound", {{"kind", "within"}, {"min", 9.8}, {"max", 10.2}}}})
          .at("id")
          .get<uint64_t>();

  const json vars = {{{"name", "a"}, {"min", 5.0}, {"max", 30.0}},
                     {{"name", "b"}, {"min", 5.0}, {"max", 30.0}}};
  const json out = app.Call("optimize", {{"variables", vars},
                                         {"satisfy", {rSum, rDiff}},
                                         {"method", "lm"},
                                         {"starts", 3},
                                         {"seed", 42},
                                         {"max_evaluations", 80},
                                         {"budget_s", 30.0}});
  INFO(out.dump(1));
  CHECK(out.at("method") == "lm");
  CHECK(out.at("feasible") == true);
  CHECK(out.at("starts").size() == 3);
  const json bestVals = out.at("best").at("values");
  CHECK(std::abs(bestVals.at("a").get<double>() - 20.0) < 0.25);
  CHECK(std::abs(bestVals.at("b").get<double>() - 10.0) < 0.25);
  // apply defaults to false: document stays untouched.
  CHECK(app.state.projectSymbols.at("a") == 6.0);
  CHECK(app.state.projectSymbols.at("b") == 6.0);

  // Now apply: true -> commits both variables in ONE undo step.
  const json applied = app.Call("optimize", {{"variables", vars},
                                             {"satisfy", {rSum, rDiff}},
                                             {"max_evaluations", 60},
                                             {"budget_s", 30.0},
                                             {"apply", true}});
  INFO(applied.dump(1));
  CHECK(applied.at("applied") == true);
  CHECK(applied.at("regen").at("ok") == true);
  CHECK(std::abs(app.state.projectSymbols.at("a") - 20.0) < 0.25);
  CHECK(std::abs(app.state.projectSymbols.at("b") - 10.0) < 0.25);

  ui::GlobalUndo(app.state);
  CHECK(app.state.projectSymbols.at("a") == 6.0);
  CHECK(app.state.projectSymbols.at("b") == 6.0);
}

TEST_CASE("optimize reports nearest point on infeasible satisfy without "
          "mutating on apply",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 10.0, 10.0);
  const uint64_t req =
      app.Call("add_requirement",
               {{"name", "unreachable"},
                {"measure", {{"kind", "expression"}, {"expression", "a"}}},
                {"bound", {{"kind", "within"}, {"min", 80.0}, {"max", 90.0}}}})
          .at("id")
          .get<uint64_t>();
  const json out =
      app.Call("optimize",
               {{"variables", {{{"name", "a"}, {"min", 5.0}, {"max", 30.0}}}},
                {"satisfy", {req}},
                {"max_evaluations", 20},
                {"budget_s", 30.0},
                {"apply", true}});
  INFO(out.dump(1));
  CHECK(out.at("feasible") == false);
  CHECK(out.at("applied") == false);
  CHECK(std::abs(out.at("best").at("values").at("a").get<double>() - 30.0) <
        1e-3);
  CHECK(app.state.projectSymbols.at("a") == 10.0);
}

TEST_CASE("optimize grid searches discrete lists and lookup table column",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 10.0, 16.0);
  lookuptable::Table tbl;
  tbl.name = "widths";
  tbl.columns = {"w"};
  tbl.rows = {{"S", {8.0}}, {"M", {12.0}}, {"L", {18.0}}};
  REQUIRE(ui::SetProjectTable(app.state, std::move(tbl)).empty());

  const uint64_t rArea =
      app.Call("add_requirement",
               {{"name", "min_area"},
                {"measure", {{"kind", "expression"}, {"expression", "a * b"}}},
                {"bound", {{"kind", "at_least"}, {"value", 150.0}}}})
          .at("id")
          .get<uint64_t>();
  const uint64_t rVol =
      app.Call("add_requirement",
               {{"name", "vol"},
                {"measure", {{"kind", "volume"}, {"document", app.PartId()}}},
                {"bound", {{"kind", "at_most"}, {"value", 5000.0}}}})
          .at("id")
          .get<uint64_t>();

  const json vars = {{{"name", "a"}, {"table", "widths"}, {"column", "w"}},
                     {{"name", "b"}, {"values", {10.0, 14.0, 20.0}}}};
  // 3 * 3 = 9 combinations: auto method selects grid; minimum volume with
  // a * b >= 150 is (8, 20) -> a*b = 160 -> vol = 1600 mm^3 (compare (12, 14) =
  // 1680, (18, 10) = 1800).
  const json out = app.Call("optimize", {{"variables", vars},
                                         {"satisfy", {rArea, rVol}},
                                         {"minimise", {rVol}},
                                         {"max_evaluations", 12},
                                         {"budget_s", 30.0}});
  INFO(out.dump(1));
  CHECK(out.at("method") == "grid");
  CHECK(out.at("feasible") == true);
  CHECK(out.at("evaluations") == 9);
  CHECK(out.at("best").at("values").at("a") == 8.0);
  CHECK(out.at("best").at("values").at("b") == 20.0);
  CHECK(std::abs(out.at("best").at("cost").get<double>() - 1600.0) < 1.0);

  // Explicit grid over max_evaluations refuses naming total combination count.
  CHECK_THAT(app.Refusal("optimize", {{"variables", vars},
                                      {"satisfy", {rArea}},
                                      {"method", "grid"},
                                      {"max_evaluations", 5},
                                      {"budget_s", 30.0}}),
             ContainsSubstring("9 combinations"));
}

TEST_CASE("optimize pattern searches mixed variables and minimises expression",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 6.0, 2.0);
  const uint64_t rProd =
      app.Call("add_requirement",
               {{"name", "min_prod"},
                {"measure", {{"kind", "expression"}, {"expression", "a * b"}}},
                {"bound", {{"kind", "at_least"}, {"value", 24.0}}}})
          .at("id")
          .get<uint64_t>();
  const json out =
      app.Call("optimize", {{"variables",
                             {{{"name", "a"}, {"min", 4.0}, {"max", 20.0}},
                              {{"name", "b"}, {"values", {1.0, 2.0, 4.0}}}}},
                            {"satisfy", {rProd}},
                            {"minimise", {{{"expression", "a + 2 * b"}}}},
                            {"max_evaluations", 60},
                            {"budget_s", 30.0}});
  INFO(out.dump(1));
  // With b = 4: a >= 6 -> a + 2*4 = 14 (compare b=2,a=12 -> 16; b=1,a=24 out of
  // box).
  CHECK(out.at("method") == "pattern");
  CHECK(out.at("feasible") == true);
  CHECK(out.at("best").at("cost").get<double>() < 14.5);
}

TEST_CASE("optimize enforces caps, budgets, and refusals",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 10.0, 10.0);
  const uint64_t rExpr =
      app.Call("add_requirement",
               {{"name", "a_min"},
                {"measure", {{"kind", "expression"}, {"expression", "a"}}},
                {"bound", {{"kind", "at_least"}, {"value", 12.0}}}})
          .at("id")
          .get<uint64_t>();
  const uint64_t rUnmeasured =
      app.Call("add_requirement",
               {{"name", "lit"}, {"measure", {{"kind", "check_literals"}}}})
          .at("id")
          .get<uint64_t>();

  const json contVars = {{{"name", "a"}, {"min", 5.0}, {"max", 20.0}}};
  CHECK_THAT(
      app.Refusal("optimize", {{"variables", contVars}, {"budget_s", 10.0}}),
      ContainsSubstring("max_evaluations"));
  CHECK_THAT(app.Refusal("optimize",
                         {{"variables", contVars}, {"max_evaluations", 10}}),
             ContainsSubstring("budget_s"));
  CHECK_THAT(app.Refusal("optimize", {{"variables", contVars},
                                      {"method", "nope"},
                                      {"max_evaluations", 10},
                                      {"budget_s", 10.0}}),
             ContainsSubstring("lm, grid, pattern"));
  CHECK_THAT(app.Refusal("optimize", {{"variables", contVars},
                                      {"method", "grid"},
                                      {"max_evaluations", 10},
                                      {"budget_s", 10.0}}),
             ContainsSubstring("discrete"));
  CHECK_THAT(
      app.Refusal("optimize",
                  {{"variables", {{{"name", "a"}, {"values", {5.0, 10.0}}}}},
                   {"method", "lm"},
                   {"max_evaluations", 10},
                   {"budget_s", 10.0}}),
      ContainsSubstring("continuous"));
  CHECK_THAT(app.Refusal("optimize", {{"variables", contVars},
                                      {"satisfy", {rUnmeasured}},
                                      {"max_evaluations", 10},
                                      {"budget_s", 10.0}}),
             ContainsSubstring("cannot be measured"));
  CHECK_THAT(app.Refusal("optimize", {{"variables", contVars},
                                      {"minimise", {rUnmeasured}},
                                      {"max_evaluations", 10},
                                      {"budget_s", 10.0}}),
             ContainsSubstring("verdict requirement"));
  CHECK_THAT(app.Refusal("optimize", {{"variables", contVars},
                                      {"minimise", {{{"expression", "1 +"}}}},
                                      {"max_evaluations", 10},
                                      {"budget_s", 10.0}}),
             ContainsSubstring("minimise expression"));

  // Tight cap stops search cleanly.
  const json capped = app.Call("optimize", {{"variables", contVars},
                                            {"satisfy", {rExpr}},
                                            {"max_evaluations", 1},
                                            {"budget_s", 30.0}});
  CHECK(capped.at("evaluations") == 1);
  CHECK(capped.at("stopped_by") == "max_evaluations");
}

// The plan's mechanism check: two link lengths found for a stated stroke and
// a stated reach, from three starts, each evaluation the assembly re-solved
// and its motion study run on the copies. Closed form: stroke 2 r = 80 and
// reach r + l = 160 put the crank at 40 and the rod at 120.
TEST_CASE("optimize finds a slider-crank's link lengths from its motion",
          "[requirements][optimize][motion]") {
  App app;
  const Crank c = SliderCrank(app, 30.0, 100.0, 79.8, 80.2, 159.8, 160.2);
  const json vars = {{{"name", "r"}, {"min", 25.0}, {"max", 55.0}},
                     {{"name", "l"}, {"min", 90.0}, {"max", 170.0}}};
  const json out = app.Call("optimize", {{"variables", vars},
                                         {"satisfy", {c.stroke, c.reach}},
                                         {"starts", 3},
                                         {"seed", 7},
                                         {"max_evaluations", 150},
                                         {"budget_s", 240.0}});
  INFO(out.dump(1));
  CHECK(out.at("method") == "lm");
  CHECK(out.at("feasible") == true);
  CHECK(out.at("not_measured").empty());
  const json& best = out.at("best");
  CHECK(std::abs(best.at("values").at("r").get<double>() - 40.0) < 0.1);
  CHECK(std::abs(best.at("values").at("l").get<double>() - 120.0) < 0.1);
  // The best point's readings are the mechanism's, not the formula's: the
  // stroke and reach measured from its motion agree with the closed form.
  const double r = best.at("values").at("r").get<double>();
  const double l = best.at("values").at("l").get<double>();
  CHECK(std::abs(Reading(best.at("requirements"), c.stroke)
                     ->at("value")
                     .get<double>() -
                 2.0 * r) < 1e-3);
  CHECK(
      std::abs(
          Reading(best.at("requirements"), c.reach)->at("value").get<double>() -
          (r + l)) < 1e-3);
  // Nothing in the document moved.
  CHECK(app.state.projectSymbols.at("r") == 30.0);
  CHECK(app.state.projectSymbols.at("l") == 100.0);
}

// Each point a sweep measures is its own copy: the mechanism's readings at
// every crank length are the closed form's at THAT length, and a variable
// edited by hand between two sweeps is what the second one reads -- no
// motion solved for the first is handed out for the second.
TEST_CASE("a sweep's mechanism copies read each point's own motion and "
          "follow the model between sweeps",
          "[requirements][design_sweep][motion]") {
  App app;
  const Crank c = SliderCrank(app, 30.0, 100.0, 0.0, 1000.0, 0.0, 1000.0);
  const json vars = {{{"name", "r"}, {"min", 20.0}, {"max", 40.0}}};
  const auto sweep = [&] {
    return app.Call(
        "design_sweep",
        {{"variables", vars}, {"samples", 3}, {"motion_budget_s", 120.0}});
  };
  const auto check = [&](const json& out, double l) {
    INFO(out.dump(1));
    REQUIRE(out.at("points").size() == 3);
    for (double r : {20.0, 30.0, 40.0}) {
      const json* pt = PointAt(out, "r", r);
      REQUIRE(pt != nullptr);
      CHECK(std::abs(Reading(pt->at("requirements"), c.stroke)
                         ->at("value")
                         .get<double>() -
                     2.0 * r) < 1e-3);
      CHECK(std::abs(Reading(pt->at("requirements"), c.reach)
                         ->at("value")
                         .get<double>() -
                     (r + l)) < 1e-3);
    }
  };
  check(sweep(), 100.0);
  // The rod is lengthened by hand; r = 30 is the same point as before, and
  // its inputs are not: the second sweep must solve it again.
  REQUIRE(ui::SetProjectVariable(app.state, "l", "130", "mm"));
  check(sweep(), 130.0);
  CHECK(app.state.projectSymbols.at("r") == 30.0);

  // A part left out of `documents` that reads the swept variable would keep
  // its geometry at every point while its assembly is measured: refused,
  // naming it. Both links follow `k`; only the crank is listed.
  REQUIRE(ui::SetProjectVariable(app.state, "k", "30", "mm"));
  REQUIRE(ui::SetProjectVariable(app.state, "r", "k", "mm"));
  REQUIRE(ui::SetProjectVariable(app.state, "l", "k + 70", "mm"));
  CHECK_THAT(app.Refusal("design_sweep",
                         {{"variables",
                           {{{"name", "k"}, {"min", 25.0}, {"max", 35.0}}}},
                          {"documents", {c.crankPart}},
                          {"motion_budget_s", 60.0}}),
             ContainsSubstring("places 'Rod', which reads 'k'"));
}

// The budget stops a search between and inside its batches, keeping the
// best point it measured; the answer says the budget stopped it. A target
// out of the box keeps 64 starts searching well past the budget.
TEST_CASE("optimize stops at its budget keeping the best so far",
          "[requirements][optimize]") {
  App app;
  TwoVarBlock(app, 6.0, 6.0);
  const uint64_t rSum =
      app.Call("add_requirement",
               {{"name", "unreachable"},
                {"measure", {{"kind", "expression"}, {"expression", "a + b"}}},
                {"bound", {{"kind", "within"}, {"min", 98.0}, {"max", 99.0}}}})
          .at("id")
          .get<uint64_t>();
  remote::SetTestSweepHold(150);
  const auto t0 = std::chrono::steady_clock::now();
  const json out =
      app.Call("optimize", {{"variables",
                             {{{"name", "a"}, {"min", 5.0}, {"max", 30.0}},
                              {{"name", "b"}, {"min", 5.0}, {"max", 30.0}}}},
                            {"satisfy", {rSum}},
                            {"starts", 64},
                            {"max_evaluations", 500},
                            {"budget_s", 1.0}});
  const double took =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  remote::SetTestSweepHold(0);
  INFO(out.dump(1));
  CHECK(out.at("stopped_by") == "budget");
  CHECK(out.at("evaluations").get<size_t>() < 500);
  CHECK(out.at("evaluations").get<size_t>() >= 1);
  CHECK(out.contains("best"));
  // Points waiting when the budget ran out are cut short, not waited out
  // (a hang guard: budget 1 s, each point holding 0.15 s).
  CHECK(took < 30.0);
}
