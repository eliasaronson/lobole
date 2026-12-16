// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The design sweep (docs/requirements/README.md#design-sweep), through the
// RPC handler on an AppState with no server: the model regenerated over a
// variable's range on copies, where it breaks bracketed and named, and the
// user's document left as it was.

#include "MemoryRefusal.h"
#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/DesignSweep.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/CurveFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/fem/SimDocument.h"
#include "remote/RemoteRequirements.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/SimRunActions.h"
#include "ui/SimulationActions.h"
#include "ui/VariableActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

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

// A 20 x 20 block `t` thick with every edge filleted at `r`: the fillet
// cannot round a wall thinner than twice its radius.
void FilletedBlock(App& app) {
  REQUIRE(ui::SetProjectVariable(app.state, "t", "10", "mm, the wall"));
  REQUIRE(ui::SetProjectVariable(app.state, "r", "2", "mm, its edges"));
  Document& doc = *app.state.document;
  auto box =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0, 10.0, 20.0);
  box->height.expr = "t";
  doc.AddFeature(std::move(box));
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];
  std::vector<ElementRef> edges;
  const size_t n = body.shape.GenerateEdgePolylines().size();
  for (size_t e = 0; e < n; e++)
    if (const std::string* name =
            body.elementMap.EdgeNameOf(static_cast<int>(e)))
      edges.push_back({body.createdBy, *name});
  REQUIRE(edges.size() == 12);
  auto fillet = std::make_unique<FilletFeature>("Edges round", edges, 2.0);
  fillet->radius.expr = "r";
  doc.AddFeature(std::move(fillet));
  REQUIRE(doc.GetBodies().size() == 1);
  REQUIRE(doc.GetFeature(1)->GetError().empty());
}

const json* PointAt(const json& out, const std::string& name, double v) {
  for (const json& p : out.at("points"))
    if (std::abs(p.at("values").at(name).get<double>() - v) < 1e-9)
      return &p;
  return nullptr;
}

} // namespace

TEST_CASE("a sweep breaks where the fillet cannot round the wall, and names "
          "it",
          "[requirements][design_sweep]") {
  App app;
  FilletedBlock(app);
  const json out =
      app.Call("design_sweep",
               {{"variables", {{{"name", "t"}, {"min", 2.0}, {"max", 20.0}}}}});
  REQUIRE(out.at("points").size() == 5); // 2, 6.5, 11, 15.5, 20
  CHECK(out.at("base").at("ok") == true);
  const json* thin = PointAt(out, "t", 2.0);
  REQUIRE(thin != nullptr);
  CHECK(thin->at("ok") == false);
  CHECK(thin->at("parts")[0].at("regen") == "broken");
  CHECK(thin->at("parts")[0].at("broken")[0].at("name") == "Edges round");
  CHECK(PointAt(out, "t", 6.5)->at("ok") == true);
  const json& below = out.at("first_failure").at("t").at("below");
  // Between the samples either side of 2 r = 4.
  CHECK(below.at("failed").get<double>() == 2.0);
  CHECK(below.at("last_ok").get<double>() == 6.5);
  CHECK_THAT(below.at("why").get<std::string>(),
             ContainsSubstring("Edges round"));
  CHECK_FALSE(out.at("first_failure").at("t").contains("above"));

  // refine narrows the bracket round 2 r.
  const json fine =
      app.Call("design_sweep",
               {{"variables", {{{"name", "t"}, {"min", 2.0}, {"max", 20.0}}}},
                {"refine", 5}});
  const json& b = fine.at("first_failure").at("t").at("below");
  const double failed = b.at("failed").get<double>();
  const double ok = b.at("last_ok").get<double>();
  CHECK(ok - failed <= (6.5 - 2.0) / 32.0 + 1e-9);
  CHECK(failed <= 4.0 + 1e-6);
  CHECK(ok >= 4.0 - (6.5 - 2.0) / 32.0);
  CHECK(fine.at("points").size() == 10);
}

TEST_CASE("the user's document is as it was after a sweep",
          "[requirements][design_sweep]") {
  App app;
  FilletedBlock(app);
  Document& doc = *app.state.document;
  const uint64_t version = doc.Version();
  const double volume = doc.GetBodies()[0].shape.Volume();
  const auto params = app.state.projectParameters;
  app.Call("design_sweep",
           {{"variables", {{{"name", "t"}, {"min", 2.0}, {"max", 20.0}}}},
            {"samples", 3}});
  CHECK(app.state.document.get() == &doc);
  CHECK(doc.Version() == version);
  CHECK(doc.GetBodies().size() == 1);
  CHECK(doc.GetBodies()[0].shape.Volume() == volume);
  REQUIRE(app.state.projectParameters.size() == params.size());
  for (size_t i = 0; i < params.size(); i++) {
    CHECK(app.state.projectParameters[i].expression == params[i].expression);
    CHECK(app.state.projectParameters[i].value == params[i].value);
  }
  CHECK(app.state.projectSymbols.at("t") == 10.0);
}

#ifdef HAVE_PLANEGCS
TEST_CASE("a triangle swept over a side stops solving past the other two",
          "[requirements][design_sweep][sketch]") {
  App app;
  REQUIRE(ui::SetProjectVariable(app.state, "a", "10", ""));
  REQUIRE(ui::SetProjectVariable(app.state, "b", "10", ""));
  REQUIRE(ui::SetProjectVariable(app.state, "c", "12", ""));
  auto sk =
      std::make_unique<SketchFeature>("Triangle", SketchPlane(PlaneType::XY));
  const uint32_t l1 = sk->AddEntity(sketch::Line{{0, 0}, {12, 0}});
  const uint32_t l2 = sk->AddEntity(sketch::Line{{12, 0}, {6, 8}});
  const uint32_t l3 = sk->AddEntity(sketch::Line{{6, 8}, {0, 0}});
  using K = sketch::ConstraintKind;
  sk->constraints.push_back({K::Coincident, {l1, 1}, {l2, 0}});
  sk->constraints.push_back({K::Coincident, {l2, 1}, {l3, 0}});
  sk->constraints.push_back({K::Coincident, {l3, 1}, {l1, 0}});
  const auto side = [&](uint32_t line, const char* expr) {
    sketch::Constraint d{K::Distance, {line, 0}, {line, 1}, 10.0};
    d.valueExpr = expr;
    sk->constraints.push_back(d);
  };
  side(l1, "c");
  side(l2, "a");
  side(l3, "b");
  app.state.document->AddFeature(std::move(sk));
  const json out =
      app.Call("design_sweep",
               {{"variables", {{{"name", "c"}, {"min", 5.0}, {"max", 30.0}}}},
                {"samples", 6}}); // 5, 10, 15, 20, 25, 30
  const auto sketchOk = [&](double c) {
    const json* p = PointAt(out, "c", c);
    REQUIRE(p != nullptr);
    for (const json& s : p->at("parts")[0].value("sketches", json::array()))
      if (!s.at("ok").get<bool>())
        return false;
    return true;
  };
  CHECK(sketchOk(15.0));
  CHECK_FALSE(sketchOk(25.0));
  CHECK_FALSE(sketchOk(30.0));
  CHECK(PointAt(out, "c", 25.0)->at("ok") == false);
  const json& above = out.at("first_failure").at("c").at("above");
  CHECK(above.at("failed").get<double>() > 20.0 - 1e-9);
  CHECK(above.at("last_ok").get<double>() <= 20.0 + 1e-9);
  CHECK_THAT(above.at("why").get<std::string>(), ContainsSubstring("Triangle"));
}
#endif

TEST_CASE("corners add the box's 2^n corners and its centre",
          "[requirements][design_sweep]") {
  for (size_t n = 1; n <= 3; n++) {
    sweep::Spec spec;
    spec.samples = 2;
    spec.corners = true;
    for (size_t i = 0; i < n; i++)
      spec.variables.push_back({"v" + std::to_string(i), 1.0, 2.0, 0, 1.5});
    const auto chunks = sweep::PlanChunks(spec);
    REQUIRE(chunks.size() == n + 1);
    CHECK(chunks.back().variable == -1);
    CHECK(chunks.back().points.size() == (size_t{1} << n) + 1);
    CHECK(sweep::PlannedCount(spec) == 2 * n + (size_t{1} << n) + 1);
  }
}

TEST_CASE("from_requirements takes a within range and refuses a one-sided "
          "one",
          "[requirements][design_sweep]") {
  App app;
  REQUIRE(ui::SetProjectVariable(app.state, "t", "10", ""));
  REQUIRE(ui::SetProjectVariable(app.state, "od", "18", ""));
  auto box =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0, 10.0, 20.0);
  box->height.expr = "t";
  app.state.document->AddFeature(std::move(box));
  app.Call("add_requirement",
           {{"name", "wall"},
            {"measure", {{"kind", "expression"}, {"expression", "t"}}},
            {"bound", {{"kind", "within"}, {"min", 5}, {"max", "od - 3"}}}});
  const json plan =
      app.Call("design_sweep", {{"from_requirements", true}, {"samples", 2}});
  REQUIRE(plan.at("variables").size() == 1);
  CHECK(plan.at("variables")[0].at("name") == "t");
  CHECK(plan.at("variables")[0].at("min") == 5.0);
  CHECK(plan.at("variables")[0].at("max") == 15.0);

  App one;
  REQUIRE(ui::SetProjectVariable(one.state, "t", "10", ""));
  auto box2 =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0, 10.0, 20.0);
  box2->height.expr = "t";
  one.state.document->AddFeature(std::move(box2));
  one.Call("add_requirement",
           {{"name", "thick enough"},
            {"measure", {{"kind", "expression"}, {"expression", "t"}}},
            {"bound", {{"kind", "at_least"}, {"value", 4}}}});
  CHECK_THAT(one.Refusal("design_sweep", {{"from_requirements", true}}),
             ContainsSubstring("one side only; give its max"));
  // Its other end in variables completes it.
  const json both =
      one.Call("design_sweep", {{"from_requirements", true},
                                {"samples", 2},
                                {"variables", {{{"name", "t"}, {"max", 12}}}}});
  CHECK(both.at("variables")[0].at("min") == 4.0);
  CHECK(both.at("variables")[0].at("max") == 12.0);
}

TEST_CASE("a design sweep is refused before anything starts",
          "[requirements][design_sweep]") {
  App app;
  FilletedBlock(app);
  REQUIRE(ui::SetProjectVariable(app.state, "unused", "3", ""));
  const json t{{"name", "t"}, {"min", 2.0}, {"max", 20.0}};
  CHECK_THAT(
      app.Refusal("design_sweep",
                  {{"variables", {{{"name", "tt"}, {"min", 1}, {"max", 2}}}}}),
      ContainsSubstring("variables in scope: t, r, unused"));
  CHECK_THAT(app.Refusal("design_sweep",
                         {{"variables",
                           {{{"name", "unused"}, {"min", 1}, {"max", 2}}}}}),
             ContainsSubstring("no part or assembly reads 'unused'"));
  CHECK_THAT(
      app.Refusal("design_sweep",
                  {{"variables", {{{"name", "t"}, {"min", 5}, {"max", 2}}}}}),
      ContainsSubstring("is above max"));
  CHECK_THAT(app.Refusal("design_sweep", {{"variables", {t}}, {"samples", 40}}),
             ContainsSubstring("`samples` is a whole number from 2 to 33"));
  CHECK_THAT(app.Refusal("design_sweep", {{"variables", {t}}, {"refine", 9}}),
             ContainsSubstring("`refine` is a whole number from 0 to 8"));
  CHECK_THAT(
      app.Refusal("design_sweep",
                  {{"variables", {t}}, {"samples", 33}, {"max_points", 20}}),
      ContainsSubstring("would run 33 points, over the cap of 20"));
  CHECK_THAT(
      app.Refusal("design_sweep", {{"variables", {t}}, {"documents", {99}}}),
      ContainsSubstring("document 99 is gone"));
  CHECK_THAT(
      app.Refusal("design_sweep",
                  {{"variables",
                    {{{"name", "t"}, {"min", 1}, {"max", 2}, {"step", 1}}}}}),
      ContainsSubstring(
          "unknown key 'step' (accepted: name, min, max, scope)"));
  CHECK_THAT(app.Refusal("design_sweep", {{"from_requirements", true}}),
             ContainsSubstring("no expression requirement bounds one bare"));
  // A configuration that holds the variable: the sweep would change nothing.
  Document& doc = *app.state.document;
  Configuration& c = doc.AddConfiguration("Thick");
  c.parameterOverrides.push_back({"t", "12"});
  const uint64_t cid = c.id;
  REQUIRE(doc.SetActiveConfiguration(cid));
  CHECK_THAT(app.Refusal("design_sweep", {{"variables", {t}}}),
             ContainsSubstring("configuration 'Thick', which overrides 't'"));
}

// Stage B: an assembly sweep copies subtrees once per (part, config), re-solves
// mates and motion studies kinematics-only for motion_value and clearance, and
// runs clash detection only when motion_clean is measured. Also checks
// motion_budget_s refusals and exhaustion.
TEST_CASE("an assembly sweep measures motion_value, motion clearance, and "
          "motion_clean",
          "[requirements][design_sweep]") {
  App app;
  REQUIRE(ui::SetProjectVariable(app.state, "arm_len", "25", "mm, arm"));

  // Part 0: Base carrier (empty static part) and Part 1: moving Arm (`arm_len`
  // along +X from [2, -2, -2], 4x4), Part 2: fixed Post at x = 22..26, y =
  // -2..2.
  const uint64_t basePartId = app.PartId();
  const size_t armSlot = ui::AddPart(app.state, "Arm");
  const uint64_t armPartId = app.state.parts[armSlot].id;
  {
    auto box =
        std::make_unique<BoxFeature>("ArmBox", glm::dvec3(2, -2, -2), 25, 4, 4);
    box->width.expr = "arm_len";
    app.state.document->AddFeature(std::move(box));
    // The arm's tip, a Frame that follows its length.
    auto tip = std::make_unique<FrameFeature>("Tip", FrameKind::Explicit);
    tip->origin[0] = 27.0;
    tip->originExpr[0] = "arm_len + 2";
    app.state.document->AddFeature(std::move(tip));
    REQUIRE(app.state.document->GetBodies().size() == 1);
  }
  const uint64_t tipId = app.state.document->GetFeature(1)->GetId();
  const size_t postSlot = ui::AddPart(app.state, "Post");
  const uint64_t postPartId = app.state.parts[postSlot].id;
  {
    app.state.document->AddFeature(std::make_unique<BoxFeature>(
        "PostBox", glm::dvec3(-2, -2, -2), 4, 4, 4));
    REQUIRE(app.state.document->GetBodies().size() == 1);
  }

  const size_t asmSlot = ui::AddAssembly(app.state, "Linkage");
  const uint64_t asmId = app.state.parts[asmSlot].id;
  AssemblyDocument& asmDoc = *app.state.assembly;

  Occurrence baseOcc;
  baseOcc.name = "Base";
  baseOcc.partId = basePartId;
  baseOcc.fixed = true;
  const uint64_t baseOccId = asmDoc.AddOccurrence(std::move(baseOcc));

  Occurrence armOcc;
  armOcc.name = "Arm";
  armOcc.partId = armPartId;
  const uint64_t armOccId = asmDoc.AddOccurrence(std::move(armOcc));

  Occurrence postOcc;
  postOcc.name = "Post";
  postOcc.partId = postPartId;
  postOcc.position = glm::dvec3(0.0, 22.0, 0.0);
  const uint64_t postOccId = asmDoc.AddOccurrence(std::move(postOcc));

  const auto originConn = [](uint64_t occ) {
    Connector c;
    c.occurrenceId = occ;
    c.anchor.origin = true;
    return c;
  };
  Mate rev;
  rev.name = "Pivot";
  rev.type = MateType::Revolute;
  rev.a = originConn(baseOccId);
  rev.b = originConn(armOccId);
  const uint64_t revId = asmDoc.AddMate(std::move(rev));

  Mate holdPost;
  holdPost.name = "PostMount";
  holdPost.type = MateType::Fastened;
  holdPost.a = originConn(baseOccId);
  holdPost.b = originConn(postOccId);
  holdPost.dy = ExprValue(22.0);
  asmDoc.AddMate(std::move(holdPost));

  ui::SolveActiveAssemblyReport(app.state);

  MotionStudy ms;
  ms.name = "SweepTurn";
  ms.driverMate = revId;
  ms.driverDof = MateDof::Rotation;
  ms.from = 0.0;
  ms.to = angles::ToRadians(90.0);
  ms.samples = 7;
  ms.checkClash = true;
  const uint64_t msId = asmDoc.AddMotionStudy(std::move(ms));

  // motion_value: tip y position at driver = 90 deg is (2 + arm_len).
  const json mvAdded = app.Call(
      "add_requirement",
      {{"name", "tip y at 90"},
       {"measure",
        {{"kind", "motion_value"},
         {"document", asmId},
         {"study", msId},
         {"reading",
          {{"quantity", "position"},
           {"a", {{"occurrence", armOccId}, {"anchor", {{"frame", tipId}}}}},
           {"along", {0, 1, 0}}}},
         {"take", "max"}}},
       {"bound", {{"kind", "within"}, {"min", 15.0}, {"max", 24.0}}}});
  (void)mvAdded;

  // clearance over motion_study: arm clears Post at x=0,y=22 (size 4x4 -> y in
  // [20, 24]).
  app.Call("add_requirement",
           {{"name", "post clearance"},
            {"measure",
             {{"kind", "clearance"},
              {"document", asmId},
              {"a", armOccId},
              {"b", postOccId},
              {"motion_study", msId},
              {"mode", "mesh"}}},
            {"bound", {{"kind", "at_least"}, {"value", 1.0}}}});

  const json vars = {{{"name", "arm_len"}, {"min", 12.0}, {"max", 24.0}}};
  CHECK_THAT(app.Refusal("design_sweep", {{"variables", vars}}),
             ContainsSubstring("motion_budget_s"));
  CHECK_THAT(app.Refusal("design_sweep",
                         {{"variables", vars}, {"motion_budget_s", -2.0}}),
             ContainsSubstring("above 0"));

  const json out = app.Call(
      "design_sweep",
      {{"variables", vars}, {"samples", 3}, {"motion_budget_s", 60.0}});
  INFO(out.dump(1));
  REQUIRE(out.contains("motions"));
  CHECK(out.at("not_swept").empty());
  CHECK(out.at("motions").at("budget_spent") == false);
  for (const json& mr : out.at("motions").at("requirements"))
    CHECK(mr.at("kinematics_only") == true);

  // The tip's y at 90 degrees is 2 + arm_len at every point: each point's
  // reading is its own copy's, not the base's.
  for (double len : {12.0, 18.0, 24.0}) {
    const json* pt = PointAt(out, "arm_len", len);
    REQUIRE(pt != nullptr);
    double gotY = 0.0;
    for (const json& r : pt->at("requirements"))
      if (r.at("name") == "tip y at 90")
        gotY = r.at("value").get<double>();
    CHECK(std::abs(gotY - (len + 2.0)) < 1e-4);
  }

  // Add motion_clean on the same study -> forces checkClash = true.
  app.Call(
      "add_requirement",
      {{"name", "arm no clash"},
       {"measure",
        {{"kind", "motion_clean"}, {"document", asmId}, {"study", msId}}}});
  const json outClash = app.Call(
      "design_sweep",
      {{"variables", vars}, {"samples", 3}, {"motion_budget_s", 60.0}});
  INFO(outClash.dump(1));
  bool sawNonKinematics = false;
  for (const json& mr : outClash.at("motions").at("requirements"))
    if (mr.at("name") == "arm no clash") {
      CHECK(mr.at("kinematics_only") == false);
      sawNonKinematics = true;
    }
  CHECK(sawNonKinematics);
  // At arm_len = 24: tip reaches y = 26, smashing straight through Post
  // [20..24].
  const json* ptClash = PointAt(outClash, "arm_len", 24.0);
  REQUIRE(ptClash != nullptr);
  for (const json& r : ptClash->at("requirements"))
    if (r.at("name") == "arm no clash")
      CHECK(r.at("state") == "fail");
  const json* ptClear = PointAt(outClash, "arm_len", 12.0);
  REQUIRE(ptClear != nullptr);
  for (const json& r : ptClear->at("requirements"))
    if (r.at("name") == "arm no clash")
      CHECK(r.at("state") == "pass");

  // The same points again solve nothing: every run is in the cache by its
  // inputs, so even a budget spent before the first point costs no reading.
  const json again = app.Call(
      "design_sweep",
      {{"variables", vars}, {"samples", 3}, {"motion_budget_s", 1e-6}});
  CHECK(again.at("motions").at("solved") == 0);
  CHECK(again.at("motions").at("budget_spent") == false);
  // New points with that budget: spent before they solve, each motion
  // reading unresolved saying so.
  const json tight = app.Call(
      "design_sweep",
      {{"variables", {{{"name", "arm_len"}, {"min", 13.0}, {"max", 23.0}}}},
       {"samples", 3},
       {"motion_budget_s", 1e-6}});
  INFO(tight.dump(1));
  CHECK(tight.at("motions").at("budget_spent") == true);
  const json* spent = PointAt(tight, "arm_len", 13.0);
  REQUIRE(spent != nullptr);
  for (const json& r : spent->at("requirements"))
    if (r.at("name") == "tip y at 90") {
      CHECK(r.at("state") == "unresolved");
      CHECK_THAT(r.at("note").get<std::string>(),
                 ContainsSubstring("motion budget"));
    }
}

TEST_CASE("a sweep measures beam study_result across variable changes",
          "[requirements][design_sweep][fem][beam]") {
  App app;
  REQUIRE(ui::SetProjectVariable(app.state, "od", "25", "mm, tube OD"));
  Document& doc = *app.state.document;
  auto path = std::make_unique<CurveFeature>("Span CL", Curve3DKind::BentPath);
  path->points = {{0, 0, 0}, {500, 0, 0}};
  path->radius = ExprValue(40.0);
  doc.AddFeature(std::move(path));
  const uint64_t pathId = doc.GetFeature(0)->GetId();
  auto pipe = std::make_unique<PipeFeature>("Span", pathId, 25.0, 2.0);
  pipe->outerDiameter.expr = "od";
  pipe->SetMaterial("steel_4130_normalized");
  doc.AddFeature(std::move(pipe));
  REQUIRE(doc.GetBodies().size() == 1);

  fem::SimDocument sim;
  sim.SetSubject({fem::SubjectKind::Part, app.PartId(), 0, "Span"});
  fem::Study& st = sim.AddStudy("Cantilever");
  st.model = fem::StudyModel::Beam;
  fem::Load fixed;
  fixed.id = sim.AllocateId();
  fixed.type = fem::LoadType::Fixed;
  fixed.pointsMm.push_back({ExprValue(0.0), ExprValue(0.0), ExprValue(0.0)});
  st.loads.push_back(fixed);
  fem::Load force;
  force.id = sim.AllocateId();
  force.type = fem::LoadType::Force;
  force.pointsMm.push_back({ExprValue(500.0), ExprValue(0.0), ExprValue(0.0)});
  force.magnitude = 500.0;
  force.direction = {0, 0, -1};
  st.loads.push_back(force);
  const uint64_t sid = st.id;
  REQUIRE(ui::AddSimulation(app.state, "Frame sim", std::move(sim)) == 1);
  ui::SetActivePart(app.state, 0);

  app.Call("add_requirement",
           {{"name", "beam deflection"},
            {"measure",
             {{"kind", "study_result"},
              {"document", app.PartId()},
              {"study", sid},
              {"quantity", "max_displacement"}}},
            {"bound", {{"kind", "at_most"}, {"value", 5.0}}}});

  const json out =
      app.Call("design_sweep",
               {{"variables", {{{"name", "od"}, {"min", 20.0}, {"max", 40.0}}}},
                {"samples", 3},
                {"study_budget_s", 60.0}});
  INFO(out.dump(1));
  CHECK(out.at("not_swept").empty());
  const json* thin = PointAt(out, "od", 20.0);
  const json* thick = PointAt(out, "od", 40.0);
  REQUIRE(thin != nullptr);
  REQUIRE(thick != nullptr);
  double dThin = 0.0, dThick = 0.0;
  for (const json& r : thin->at("requirements"))
    if (r.at("name") == "beam deflection")
      dThin = r.at("value").get<double>();
  for (const json& r : thick->at("requirements"))
    if (r.at("name") == "beam deflection")
      dThick = r.at("value").get<double>();
  CHECK(dThin > dThick * 3.0);
}

#ifdef HAVE_NETGEN
namespace {

// A steel plate 60 long, 20 wide and `t` thick (a project variable), a
// cantilever: clamped at x = 0, pushed across its thickness at x = 60 by
// 40 N, in a simulation whose study states two requirements, its factor of
// safety and its deflection. Returns the study's id.
uint64_t WallCantilever(App& app, double t) {
  REQUIRE(ui::SetProjectVariable(app.state, "t", std::to_string(t),
                                 "mm, the wall"));
  Document& doc = *app.state.document;
  auto box =
      std::make_unique<BoxFeature>("Wall", glm::dvec3(0.0), 60.0, t, 20.0);
  box->height.expr = "t";
  box->SetMaterial("steel");
  doc.AddFeature(std::move(box));
  const Body& body = doc.GetBodies().at(0);
  ElementRef x0, x1;
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    if (info && std::abs(info->centroid.x) < 1e-6)
      x0 = ElementRef{body.createdBy, name};
    if (info && std::abs(info->centroid.x - 60.0) < 1e-6)
      x1 = ElementRef{body.createdBy, name};
  }
  REQUIRE_FALSE(x0.name.empty());
  REQUIRE_FALSE(x1.name.empty());
  fem::SimDocument sim;
  sim.SetSubject({fem::SubjectKind::Part, app.PartId(), 0, "Wall"});
  sim.SetMesh({ExprValue{1.5}, {}});
  fem::Study& st = sim.AddStudy("Bend");
  st.converge = fem::ConvergeMode::Never;
  fem::Load fixed;
  fixed.id = sim.AllocateId();
  fixed.type = fem::LoadType::Fixed;
  fixed.face = x0;
  st.loads.push_back(fixed);
  fem::Load force;
  force.id = sim.AllocateId();
  force.type = fem::LoadType::Force;
  force.face = x1;
  force.magnitude = 40.0;
  force.direction = glm::dvec3(0, -1, 0);
  st.loads.push_back(force);
  const uint64_t sid = st.id;
  REQUIRE(ui::AddSimulation(app.state, "Wall simulation", std::move(sim)) == 1);
  ui::SetActivePart(app.state, 0);
  app.Call("add_requirement",
           {{"name", "wall holds"},
            {"measure",
             {{"kind", "study_result"},
              {"document", app.PartId()},
              {"study", sid},
              {"quantity", "factor_of_safety"}}},
            {"bound", {{"kind", "at_least"}, {"value", 2.0}}}});
  app.Call("add_requirement",
           {{"name", "tip deflection"},
            {"measure",
             {{"kind", "study_result"},
              {"document", app.PartId()},
              {"study", sid},
              {"quantity", "max_displacement"}}},
            {"bound", {{"kind", "at_most"}, {"value", 5.0}}}});
  return sid;
}

double Reading(const json& point, const std::string& name) {
  for (const json& r : point.at("requirements"))
    if (r.at("name") == name) {
      INFO(r.dump());
      REQUIRE(r.contains("value"));
      return r.at("value").get<double>();
    }
  FAIL("no requirement " << name);
  return 0.0;
}

} // namespace

// A sweep of a wall's thickness solves its study at each point
// (docs/requirements/README.md#design-sweep): each point's deflection is
// the cantilever's F L^3 / (3 E I), its factor of safety grows with the
// wall, a stored result answers the point it was solved at, and the same
// sweep again solves nothing.
TEST_CASE("a sweep of wall thickness solves its study at every point, "
          "reused on a rerun",
          "[requirements][design_sweep][fem][slow]") {
  MEMORY_CEILING(0.15, 0, 22000);
  App app;
  const uint64_t sid = WallCantilever(app, 4.0);
  // The base solved in the app first: its stored result answers that point.
  std::string err;
  const uint64_t simSlot = app.state.parts.at(1).id;
  REQUIRE_RUN(ui::RunSimStudyAndCache(app.state, simSlot, sid, &err));
  INFO(err);
  ui::SetActivePart(app.state, 0);
  const json req = {
      {"variables", {{{"name", "t"}, {"min", 2.0}, {"max", 6.0}}}},
      {"samples", 3},
      {"study_budget_s", 600}};
  const json out = app.Call("design_sweep", req);
  INFO(out.dump(1));
  REQUIRE(out.contains("studies"));
  CHECK(out.at("not_swept").empty());
  // 2, 4, 6 and the base (4, from the stored result): two solves.
  CHECK(out.at("studies").at("solved") == 2);
  CHECK(out.at("studies").at("reused").get<int>() >= 2);
  CHECK(out.at("studies").at("budget_spent") == false);
  const double E = 1000.0 * CADMaterials::MaterialLibrary::GetMaterial(
                                CADMaterials::MaterialType::STEEL)
                                .youngGPa;
  const double F = 40.0, L = 60.0, b = 20.0;
  double lastFos = 0.0;
  for (double t : {2.0, 4.0, 6.0}) {
    const json* p = PointAt(out, "t", t);
    REQUIRE(p != nullptr);
    const double I = b * t * t * t / 12.0;
    const double closed = F * L * L * L / (3.0 * E * I);
    const double got = Reading(*p, "tip deflection");
    INFO("t " << t << ": deflection " << got << " mm, F L^3/3EI " << closed);
    // A wall 20 wide is a little stiffer than Euler-Bernoulli's beam (the
    // clamp's Poisson hold, a plate's anticlastic bending): 1-3 % here.
    CHECK(std::abs(got - closed) < 0.05 * closed);
    const double fos = Reading(*p, "wall holds");
    CHECK(fos > lastFos);
    lastFos = fos;
  }
  // The thin wall fails its factor of safety (yield over a peak that grows
  // as 1/t^2), the thick one holds.
  CHECK(PointAt(out, "t", 2.0)->at("ok") == false);
  CHECK(PointAt(out, "t", 6.0)->at("ok") == true);

  // Again: nothing solved.
  const json again = app.Call("design_sweep", req);
  CHECK(again.at("studies").at("solved") == 0);
  for (double t : {2.0, 4.0, 6.0})
    CHECK(Reading(*PointAt(again, "t", t), "tip deflection") ==
          Reading(*PointAt(out, "t", t), "tip deflection"));
}

// What would make a sweep that solves studies unbounded is refused before
// anything starts: no budget stated, and a study that refines until it
// settles however long that takes. A budget on a sweep that solves nothing
// is refused too.
TEST_CASE("a sweep that solves studies states its budget and refuses "
          "converge always",
          "[requirements][design_sweep][fem]") {
  App app;
  const uint64_t sid = WallCantilever(app, 4.0);
  const json vars = {{{"name", "t"}, {"min", 2.0}, {"max", 6.0}}};
  CHECK_THAT(app.Refusal("design_sweep", {{"variables", vars}}),
             ContainsSubstring("study_budget_s"));
  CHECK_THAT(app.Refusal("design_sweep",
                         {{"variables", vars}, {"study_budget_s", -1}}),
             ContainsSubstring("above 0"));
  fem::SimDocument* sim = ui::SimBySlotId(app.state, app.state.parts[1].id);
  REQUIRE(sim != nullptr);
  fem::Study st = *sim->FindStudy(sid);
  st.converge = fem::ConvergeMode::Always;
  REQUIRE(sim->ReplaceStudy(st));
  CHECK_THAT(app.Refusal("design_sweep",
                         {{"variables", vars}, {"study_budget_s", 60}}),
             ContainsSubstring("converges always"));
  CHECK(ui::FindBackgroundJob(app.state, "design_sweep") == nullptr);
}
#endif // HAVE_NETGEN

// A part that follows a Derived link to a rebuilt part would keep today's
// copy of it at every point (the sweep's copies carry no links): what reads
// it is listed as not swept, saying why, never measured stale.
TEST_CASE("a sweep does not measure a part that follows a link to a rebuilt "
          "one",
          "[requirements][design_sweep]") {
  App app;
  REQUIRE(ui::SetProjectVariable(app.state, "w", "10", "mm"));
  Document& source = *app.state.document;
  const uint64_t sourceId = app.PartId();
  auto box =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 10.0, 10.0, 10.0);
  box->width.expr = "w";
  source.AddFeature(std::move(box));
  REQUIRE(source.GetBodies().size() == 1);
  const json own =
      app.Call("add_requirement",
               {{"name", "source volume"},
                {"measure", {{"kind", "volume"}, {"document", sourceId}}},
                {"bound", {{"kind", "at_most"}, {"value", 1e6}}}});

  const size_t copySlot = ui::AddPart(app.state, "Copy");
  const uint64_t copyId = app.state.parts[copySlot].id;
  Document& host = *app.state.document;
  auto d = std::make_unique<DerivedFeature>("Block copy", sourceId);
  d->sourceName = "Source";
  d->reference = false;
  d->follow = true;
  REQUIRE(derived::TakeSnapshot(*d, source, host).empty());
  host.AddFeature(std::move(d));
  const json linked =
      app.Call("add_requirement",
               {{"name", "copy volume"},
                {"measure", {{"kind", "volume"}, {"document", copyId}}},
                {"bound", {{"kind", "at_most"}, {"value", 1e6}}}});

  const json out =
      app.Call("design_sweep",
               {{"variables", {{{"name", "w"}, {"min", 5.0}, {"max", 20.0}}}},
                {"samples", 2}});
  INFO(out.dump(1));
  bool listed = false;
  for (const json& n : out.at("not_swept"))
    if (n.at("id") == linked.at("id")) {
      listed = true;
      CHECK_THAT(n.at("why").get<std::string>(),
                 ContainsSubstring("'Copy' follows a link to"));
    }
  CHECK(listed);
  const json* wide = PointAt(out, "w", 20.0);
  REQUIRE(wide != nullptr);
  bool measured = false;
  for (const json& r : wide->at("requirements")) {
    CHECK(r.at("id") != linked.at("id"));
    if (r.at("id") == own.at("id")) {
      measured = true;
      CHECK(std::abs(r.at("value").get<double>() - 2000.0) < 1e-6);
    }
  }
  CHECK(measured);
}
