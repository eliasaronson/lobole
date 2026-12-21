// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// import_assembly: an assembly copied from a saved project into the open one
// with everything it needs (docs/assemblies/README.md#importing-an-assembly).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/DocumentRefs.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/Requirements.h"
#include "core/RouteSolve.h"
#include "core/features/DerivedFeature.h"
#include "core/features/FrameFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h" // SlotDoc
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DerivedActions.h"
#include "ui/DisplayPose.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/ProjectImport.h"
#include "ui/ProjectImportJob.h"
#include "ui/RouteActions.h"
#include "ui/SpringActions.h"
#include "ui/VariableActions.h"

#include "TestPaths.h"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <string>
#include <unistd.h>

namespace fs = std::filesystem;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

struct Scratch {
  fs::path dir;
  explicit Scratch(const char* name)
      : dir(fs::temp_directory_path() /
            ("lobole-import-asm-" + std::to_string(::getpid()) + "-" + name)) {
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::create_directories(dir);
  }
  ~Scratch() {
    std::error_code ec;
    fs::remove_all(dir, ec);
  }
  std::string At(const char* name) const { return (dir / name).string(); }
};

std::unique_ptr<ui::AppState> Fresh(const char* first = "Part 1") {
  auto state = std::make_unique<ui::AppState>();
  state->document = std::make_unique<Document>();
  state->commands = std::make_unique<CommandStack>();
  state->document->SetProjectSymbols(&state->projectSymbols);
  state->document->SetProjectParameters(&state->projectParameters);
  ui::EnsureParts(*state, first);
  return state;
}

size_t IndexOf(ui::AppState& s, const std::string& name) {
  for (size_t i = 0; i < s.parts.size(); i++)
    if (s.parts[i].name == name)
      return i;
  FAIL("no tab named " << name);
  return 0;
}
uint64_t IdOf(ui::AppState& s, const std::string& name) {
  return s.parts[IndexOf(s, name)].id;
}
Document& Part(ui::AppState& s, const std::string& name) {
  Document* d = ui::SlotDoc(s, IndexOf(s, name));
  REQUIRE(d != nullptr);
  return *d;
}
AssemblyDocument& Asm(ui::AppState& s, const std::string& name) {
  AssemblyDocument* a = ui::SlotAssembly(s, IndexOf(s, name));
  REQUIRE(a != nullptr);
  return *a;
}
void Show(ui::AppState& s, const std::string& name) {
  ui::SetActivePart(s, IndexOf(s, name));
}

void AddFrame(Document& d, const char* name, glm::dvec3 at, glm::dvec3 z,
              bool port = false) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int k = 0; k < 3; k++)
    f->origin[k] = at[k];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  if (port)
    f->route = FrameRoute{ExprValue{12.0}, std::nullopt, std::nullopt};
  d.AddFeature(std::move(f));
}
uint64_t FrameNamed(const Document& d, const std::string& name) {
  for (const auto& f : d.GetFeatures())
    if (f->GetName() == name)
      return f->GetId();
  FAIL("no frame " << name);
  return 0;
}

Mate Joint(const char* name, MateType type, uint64_t a, uint64_t fa, uint64_t b,
           uint64_t fb) {
  Mate m;
  m.name = name;
  m.type = type;
  m.flipped = false;
  m.a.occurrenceId = a;
  m.a.anchor.frameId = fa;
  m.b.occurrenceId = b;
  m.b.anchor.frameId = fb;
  return m;
}

// "Rig": a unit on its own, placed flexible in "Machine".
//   Rail (reads the project's rail_len, which reads half_len) is fixed;
//   Carriage (a Derived copy of Master, which nothing places) slides on it,
//   its travel an expression; two Wheels turn on it, geared 2:1 by an
//   expression; Pin's size is a table's; a hose keeping a clearance runs
//   from the rail to the carriage and a spring stands between them.
// Beside them: Spare (placed by nothing), a drawing, a requirement and a
// variable nothing of the assembly reads.
void SaveRig(const std::string& lob, double halfLen = 60.0) {
  auto owned = Fresh("Rail");
  ui::AppState& s = *owned;
  s.projectParameters.push_back(
      {"half_len", std::to_string(halfLen), "half the rail", 0.0, {}});
  s.projectParameters.push_back({"rail_len", "half_len * 2", "", 0.0, {}});
  s.projectParameters.push_back({"travel", "10", "", 0.0, {}});
  s.projectParameters.push_back({"gearing", "0 - 2", "", 0.0, {}});
  s.projectParameters.push_back({"unread", "3", "", 0.0, {}});
  lookuptable::Table pins;
  pins.name = "pins";
  pins.columns = {"d"};
  pins.rows = {{"m6", {6.0}}};
  s.projectTables.push_back(pins);
  route::RouteType hose;
  hose.name = "rig_hose";
  hose.odMm = 6.0;
  hose.wallMm = 1.0;
  hose.minBendRadiusMm = 20.0;
  s.projectRouteTypes.push_back(hose);
  ui::SyncProjectScope(s);

  const auto box = [&](const char* name, double w, double h, double d,
                       glm::vec3 at, const std::string& widthExpr = {}) {
    auto b = std::make_unique<BoxFeature>(name, at, w, h, d);
    b->width.expr = widthExpr;
    s.document->AddFeature(std::move(b));
  };
  box("Bar", 1, 10, 10, {0, -45, -25}, "rail_len"); // under the hose
  AddFrame(*s.document, "way", {0, 0, 0}, {1, 0, 0});
  AddFrame(*s.document, "axle1", {0, 50, 0}, {0, 0, 1});
  AddFrame(*s.document, "axle2", {0, 100, 0}, {0, 0, 1});
  AddFrame(*s.document, "outlet", {0, -60, 0}, {1, 0, 0}, true);
  REQUIRE(s.document->Regenerate());

  ui::AddPart(s, "Master");
  box("Block", 20, 20, 20, {0, 0, 0});
  REQUIRE(s.document->Regenerate());
  ui::AddPart(s, "Carriage");
  {
    auto d = std::make_unique<DerivedFeature>("Block copy", IdOf(s, "Master"));
    d->reference = false;
    REQUIRE(derived::TakeSnapshot(*d, Part(s, "Master"), *s.document).empty());
    s.document->AddFeature(std::move(d));
  }
  AddFrame(*s.document, "way", {0, 0, 0}, {1, 0, 0});
  AddFrame(*s.document, "inlet", {150, -20, 10}, {-1, 0, 0}, true);
  REQUIRE(s.document->Regenerate());
  ui::AddPart(s, "Wheel");
  box("Rim", 8, 8, 4, {0, 0, 0});
  AddFrame(*s.document, "axle", {0, 0, 0}, {0, 0, 1});
  REQUIRE(s.document->Regenerate());
  ui::AddPart(s, "Pin");
  box("Pin", 1, 5, 5, {0, 0, 0}, "lookup(\"pins\", \"m6\", \"d\")");
  REQUIRE(s.document->Regenerate());
  CHECK(static_cast<BoxFeature*>(s.document->GetFeature(0))->width.value ==
        6.0);
  ui::AddPart(s, "Spare");
  box("Spare", 5, 5, 5, {0, 0, 0});
  REQUIRE(s.document->Regenerate());
  s.parts[IndexOf(s, "Wheel")].folder = "Turning";
  s.tabFolders.push_back("Turning");

  ui::AddAssembly(s, "Rig");
  AssemblyDocument& a = *s.assembly;
  const auto place = [&](const char* name, const char* part, bool fixed,
                         glm::dvec3 at = glm::dvec3(0.0)) {
    Occurrence o;
    o.name = name;
    o.partId = IdOf(s, part);
    o.fixed = fixed;
    o.position = at;
    return a.AddOccurrence(o);
  };
  const Document& railDoc = Part(s, "Rail");
  const Document& carDoc = Part(s, "Carriage");
  const Document& wheelDoc = Part(s, "Wheel");
  const uint64_t rail = place("Rail", "Rail", true);
  const uint64_t carriage = place("Carriage", "Carriage", false);
  const uint64_t w1 = place("Wheel 1", "Wheel", false);
  const uint64_t w2 = place("Wheel 2", "Wheel", false);
  place("Pin", "Pin", true, {0, 0, 80});
  Mate slide =
      Joint("slide", MateType::Slider, rail, FrameNamed(railDoc, "way"),
            carriage, FrameNamed(carDoc, "way"));
  slide.offset.expr = "travel";
  slide.offset.value = 10.0;
  slide.offsetRange = MateRange{-50.0, 50.0};
  a.AddMate(slide);
  const uint64_t m1 = a.AddMate(Joint("turn 1", MateType::Revolute, rail,
                                      FrameNamed(railDoc, "axle1"), w1,
                                      FrameNamed(wheelDoc, "axle")));
  const uint64_t m2 = a.AddMate(Joint("turn 2", MateType::Revolute, rail,
                                      FrameNamed(railDoc, "axle2"), w2,
                                      FrameNamed(wheelDoc, "axle")));
  Relation gear;
  gear.name = "gear";
  gear.kind = RelationKind::Gear;
  gear.mateA = m1;
  gear.mateB = m2;
  gear.ratio.value = -2.0;
  gear.ratio.expr = "gearing";
  a.AddRelation(gear);
  ui::SolveActiveAssembly(s);

  Spring spring;
  spring.name = "Return";
  spring.a.at.occurrenceId = rail;
  spring.a.pointMm = glm::dvec3(-60, 0, 0);
  spring.b.at.occurrenceId = carriage;
  spring.b.pointMm = glm::dvec3(0, 0, 0);
  spring.freeLengthMm = 90.0;
  spring.rateNPerMm = 2.0;
  spring.wireDMm = 2.0;
  spring.coilDMm = 12.0;
  spring.coils = 8.0;
  std::string why;
  REQUIRE(ui::AddSpring(s, spring, &why) != 0);
  Route r;
  r.name = "Hose";
  r.kind = RouteKind::Hose;
  r.type = "rig_hose";
  r.slackPct = 5.0;
  r.clearanceMm = 2.0;
  for (const auto& [id, occ, frame] :
       {std::tuple{1, rail, FrameNamed(railDoc, "outlet")},
        std::tuple{2, carriage, FrameNamed(carDoc, "inlet")}}) {
    RouteNode n;
    n.id = static_cast<uint64_t>(id);
    n.kind = RouteNodeKind::Stop;
    n.at.occurrenceId = occ;
    n.at.anchor.frameId = frame;
    r.nodes.push_back(n);
  }
  const uint64_t hoseId = ui::AddRoute(s, r, &why);
  INFO(why);
  REQUIRE(hoseId != 0);

  ui::AddAssembly(s, "Machine");
  Occurrence unit;
  unit.name = "Rig";
  unit.partId = IdOf(s, "Rig");
  unit.refKind = OccurrenceRef::Assembly;
  unit.fixed = true;
  unit.flexible = true;
  s.assembly->AddOccurrence(unit);
  ui::SolveActiveAssembly(s);

  ui::AddDrawing(s, "Sheet");
  req::Requirement need = req::FromJson(
      {{"id", s.nextRequirementId++},
       {"name", "stays light"},
       {"measure", {{"kind", "expression"}, {"expression", "unread"}}},
       {"bound", {{"kind", "at_most"}, {"value", 5.0}}}});
  s.requirements.push_back(need);

  std::string err;
  const bool saved = ui::SaveProject(s, lob, &err);
  INFO(err);
  REQUIRE(saved);
}

ui::ProjectImportReport Import(ui::AppState& s, const std::string& lob,
                               const std::string& assembly = "Machine",
                               const std::string& prefix = {}) {
  auto r = ui::ImportFromProject(s, {lob, {}, assembly, prefix});
  if (!r)
    FAIL(r.error());
  return *r;
}

// Everything a refusal, or an undo, must leave as it was.
nlohmann::json World(ui::AppState& s) {
  nlohmann::json w;
  for (size_t i = 0; i < s.parts.size(); i++) {
    nlohmann::json t = {{"id", s.parts[i].id},
                        {"name", s.parts[i].name},
                        {"folder", s.parts[i].folder}};
    if (const Document* d = ui::SlotDoc(s, i))
      t["is"] = DocumentIO::DocumentFingerprint(*d);
    if (const AssemblyDocument* a = ui::SlotAssembly(s, i))
      t["is"] = DocumentIO::AssemblyFingerprint(*a);
    w["tabs"].push_back(t);
  }
  w["folders"] = s.tabFolders;
  for (const Parameter& p : s.projectParameters)
    w["variables"].push_back({p.name, p.expression, p.value});
  w["tables"] = lookuptable::ToJson(s.projectTables);
  w["types"] = route::TypesToJson(s.projectRouteTypes);
  w["active"] = s.activePart;
  return w;
}

// What the rig named with `suffix` / `varSuffix` does here: its numbers, the
// same whichever copy it is.
void CheckRig(ui::AppState& s, const std::string& suffix,
              const std::string& varSuffix, double halfLen = 60.0) {
  INFO("the rig" << suffix);
  const uint64_t built = route::BuildCount();
  Show(s, "Rig" + suffix);
  ui::SolveActiveAssembly(s);
  AssemblyDocument& a = *s.assembly;
  for (const Mate& m : a.GetMates()) {
    CHECK(m.error == "");
    CHECK(m.exprError == "");
  }
  CHECK(a.ExprProblems().empty());
  // Placed parts, by id: this copy's.
  const auto occ = [&](const std::string& name) -> const Occurrence& {
    for (const Occurrence& o : a.GetOccurrences())
      if (o.name == name)
        return o;
    FAIL("no occurrence " << name);
    return a.GetOccurrences().front();
  };
  CHECK(occ("Rail").partId == IdOf(s, "Rail" + suffix));
  CHECK(occ("Carriage").partId == IdOf(s, "Carriage" + suffix));
  CHECK(occ("Carriage").position.x == Approx(10.0));
  CHECK(static_cast<BoxFeature*>(Part(s, "Rail" + suffix).GetFeature(0))
            ->width.value == Approx(2.0 * halfLen));
  CHECK(static_cast<BoxFeature*>(Part(s, "Rail" + suffix).GetFeature(0))
            ->width.expr == "rail_len" + varSuffix);
  CHECK(static_cast<BoxFeature*>(Part(s, "Pin" + suffix).GetFeature(0))
            ->width.expr == "lookup(\"pins" + varSuffix + "\", \"m6\", \"d\")");
  const auto* copy = dynamic_cast<const DerivedFeature*>(
      Part(s, "Carriage" + suffix).GetFeature(0));
  REQUIRE(copy != nullptr);
  CHECK(copy->sourcePart == IdOf(s, "Master" + suffix));
  CHECK_FALSE(
      ui::DerivedStale(s, *copy, &Part(s, "Carriage" + suffix)).value_or(true));
  // The spring and the hose write parts of their own, which name this copy.
  REQUIRE(a.GetSprings().size() == 1);
  const Spring& spring = a.GetSprings().front();
  CHECK(spring.error == "");
  CHECK(spring.lengthMm == Approx(70.0));
  CHECK(ui::PartDocById(s, spring.partId)->SpringOwnerOf().assembly ==
        IdOf(s, "Rig" + suffix));
  REQUIRE(a.GetRoutes().size() == 1);
  const Route& hose = a.GetRoutes().front();
  CHECK(hose.error == "");
  REQUIRE(hose.solved);
  CHECK(ui::PartDocById(s, hose.partId)->RouteOwnerOf().assembly ==
        IdOf(s, "Rig" + suffix));
  CHECK(route::BuildCount() == built); // its saved run read current
  // The gear still turns the second wheel twice as far the other way.
  uint64_t first = 0, second = 0;
  for (const Mate& m : a.GetMates())
    (m.name == "turn 1"   ? first
     : m.name == "turn 2" ? second
                          : first) = m.name == "slide" ? first : m.id;
  a.FindMateById(first)->rotation = 0.3;
  ui::SolveActiveAssemblyDriven(s, first, MateDof::Rotation);
  CHECK(a.FindMateById(second)->rotation.value == Approx(-0.6));
}

} // namespace

TEST_CASE("import_assembly brings an assembly with everything it reads, and "
          "names what stays",
          "[import_assembly][project]") {
  Scratch dir("whole");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  const auto r = Import(*s, lob);
  CHECK(r.assembly == "Machine");
  CHECK(r.assemblyId == IdOf(*s, "Machine"));
  CHECK(r.suffix == "");
  CHECK(s->activePart == 0); // the tab in front stays in front
  std::set<std::string> names;
  for (const ui::ImportedDocument& d : r.documents) {
    names.insert(d.name);
    CHECK_FALSE(d.rebuilt);
    // Only the Derived copy's source is placed by nothing.
    if (d.name == "Master")
      CHECK_THAT(d.because, ContainsSubstring("Block copy"));
    else
      CHECK(d.because == "");
  }
  CHECK(names == std::set<std::string>{"Rail", "Master", "Carriage", "Wheel",
                                       "Pin", "Rig", "Machine", "Return",
                                       "Hose"});
  // rail_len is read by the rail, half_len by rail_len.
  CHECK(r.variables ==
        std::vector<std::string>{"half_len", "rail_len", "travel", "gearing"});
  CHECK(r.tables == std::vector<std::string>{"pins"});
  CHECK(r.routeTypes == std::vector<std::string>{"rig_hose"});
  std::map<std::string, std::vector<std::string>> left(r.leftBehind.begin(),
                                                       r.leftBehind.end());
  CHECK(left["part"] == std::vector<std::string>{"Spare"});
  CHECK(left["drawing"] == std::vector<std::string>{"Sheet"});
  CHECK(left["requirement"] == std::vector<std::string>{"stays light"});
  CHECK(left["variable"] == std::vector<std::string>{"unread"});
  CHECK(r.failed.empty());
  CheckRig(*s, "", "");
}

TEST_CASE("One assembly imported three times is three machines",
          "[import_assembly][project]") {
  Scratch dir("thrice");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  Import(*s, lob);
  const auto second = Import(*s, lob);
  CHECK(second.assembly == "Machine 2");
  CHECK(second.suffix == " 2");
  CHECK(second.variableSuffix == "_2");
  // The same stock hose: one datasheet, said so.
  CHECK(second.routeTypes.empty());
  CHECK(second.sharedRouteTypes == std::vector<std::string>{"rig_hose"});
  for (const ui::ImportedDocument& d : second.documents)
    CHECK_FALSE(d.rebuilt); // read under new names, not built again
  const auto third = Import(*s, lob, "Machine", "Car C: ");
  CHECK(third.assembly == "Car C: Machine");
  CHECK(third.variablePrefix == "Car_C_");
  std::set<uint64_t> ids;
  std::set<std::string> names;
  for (const ui::PartSlot& p : s->parts) {
    CHECK(ids.insert(p.id).second);
    CHECK(names.insert(p.name).second);
  }
  CheckRig(*s, "", "");
  CheckRig(*s, " 2", "_2");

  // One copy's variable moves that copy alone.
  REQUIRE(ui::SetProjectVariable(*s, "half_len_2", "75", ""));
  CheckRig(*s, "", "");
  CheckRig(*s, " 2", "_2", 75.0);
  CHECK(static_cast<BoxFeature*>(Part(*s, "Car C: Rail").GetFeature(0))
            ->width.value == Approx(120.0));

  // Placed side by side, each posed alone.
  Show(*s, "Part 1");
  ui::AddAssembly(*s, "Scene");
  std::vector<uint64_t> occs;
  for (const char* n : {"Rig", "Rig 2", "Car C: Rig"}) {
    Occurrence o;
    o.name = n;
    o.partId = IdOf(*s, n);
    o.refKind = OccurrenceRef::Assembly;
    o.fixed = true;
    o.position = {0, 500.0 * static_cast<double>(occs.size()), 0};
    occs.push_back(s->assembly->AddOccurrence(o));
  }
  ui::SolveActiveAssembly(*s);
  const AssemblyDocument& rig = Asm(*s, "Rig");
  uint64_t slide = 0, carriage = 0;
  for (const Mate& m : rig.GetMates())
    if (m.name == "slide")
      slide = m.id;
  for (const Occurrence& o : rig.GetOccurrences())
    if (o.name == "Carriage")
      carriage = o.id;
  ui::DisplayPoseRequest pose;
  for (size_t i = 0; i < occs.size(); i++)
    pose.mates.push_back(
        {{occs[i]}, slide, MateDof::Offset, 10.0 * static_cast<double>(i + 2)});
  const auto out = ui::SetDisplayPose(*s, pose);
  CHECK(out.solved.size() >= 3);
  REQUIRE(s->displayPose);
  for (size_t i = 0; i < occs.size(); i++) {
    const auto it = s->displayPose->leaves.find({occs[i], carriage});
    REQUIRE(it != s->displayPose->leaves.end());
    CHECK(it->second[3].x == Approx(10.0 * static_cast<double>(i + 2)));
    CHECK(it->second[3].y == Approx(500.0 * static_cast<double>(i)));
  }
  // Each spring drawn at its own copy's length, each hose on its ends.
  REQUIRE(out.springs.size() == 3);
  std::set<int> lengths;
  for (const auto& sp : out.springs)
    lengths.insert(static_cast<int>(std::lround(sp.lengthMm)));
  CHECK(lengths == std::set<int>{80, 90, 100});
  for (const auto& route : out.staleRoutes)
    CHECK(route.endGapMm < 1e-3);
}

TEST_CASE("An import keeps clear of names here that mean something else",
          "[import_assembly][project]") {
  Scratch dir("clash");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  // A variable and a table of the same names with other values, and a route
  // type of the same name for another hose.
  s->projectParameters.push_back({"rail_len", "1", "", 0.0, {}});
  s->projectParameters.push_back({"travel_2", "5", "", 0.0, {}});
  lookuptable::Table pins;
  pins.name = "pins";
  pins.columns = {"d"};
  pins.rows = {{"m6", {99.0}}};
  s->projectTables.push_back(pins);
  route::RouteType hose;
  hose.name = "rig_hose";
  hose.odMm = 20.0;
  hose.wallMm = 2.0;
  hose.minBendRadiusMm = 90.0;
  s->projectRouteTypes.push_back(hose);
  ui::SyncProjectScope(*s);
  const auto r = Import(*s, lob);
  CHECK(r.suffix == " 3"); // _2 is taken by travel_2
  CHECK(r.routeTypes == std::vector<std::string>{"rig_hose_3"});
  CheckRig(*s, " 3", "_3");
  CHECK(s->projectSymbols.at("rail_len") == 1.0);
  CHECK(Asm(*s, "Rig 3").GetRoutes().front().type == "rig_hose_3");
}

TEST_CASE("An import is one undo step, and comes back whole",
          "[import_assembly][project]") {
  Scratch dir("undo");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  s->projectParameters.push_back({"mine", "4", "", 0.0, {}});
  ui::SyncProjectScope(*s);
  const nlohmann::json before = World(*s);
  Import(*s, lob);
  const nlohmann::json after = World(*s);
  REQUIRE(before != after);
  REQUIRE(ui::CanGlobalUndo(*s));
  std::string why;
  ui::GlobalUndo(*s, &why);
  CHECK(why == "");
  CHECK(World(*s) == before);
  CHECK_FALSE(s->projectSymbols.contains("rail_len"));
  ui::GlobalRedo(*s, &why);
  CHECK(why == "");
  CHECK(World(*s) == after);
  CheckRig(*s, "", "");

  // With one of its tabs in front, the undo puts another there.
  Show(*s, "Rail");
  ui::GlobalUndo(*s, &why);
  CHECK(s->parts.size() == 1);
  CHECK(s->document != nullptr);
  ui::GlobalRedo(*s, &why);

  // Placed in an assembly of this project, it is not pulled from under it.
  ui::AddAssembly(*s, "Scene");
  Occurrence o;
  o.name = "One";
  o.partId = IdOf(*s, "Machine");
  o.refKind = OccurrenceRef::Assembly;
  const uint64_t placed = s->assembly->AddOccurrence(o);
  Show(*s, "Part 1");
  ui::GlobalUndo(*s, &why);
  CHECK_THAT(why, ContainsSubstring("occurrence 'One' in 'Scene'"));
  CHECK(IndexOf(*s, "Machine") > 0);
  Show(*s, "Scene");
  s->assembly->RemoveOccurrence(placed);
  Show(*s, "Part 1");
  why.clear();
  ui::GlobalUndo(*s, &why);
  CHECK(why == "");
  CHECK(s->parts.size() == 2);

  // And not brought back under a name another tab has taken.
  // (an assembly's name as much as a part's).
  ui::AddAssembly(*s, "Machine");
  ui::GlobalRedo(*s, &why);
  CHECK_THAT(why, ContainsSubstring("'Machine'"));
  CHECK(s->parts.size() == 3);
}

TEST_CASE("import_assembly refuses, changing nothing, what it cannot bring "
          "as it is",
          "[import_assembly][project]") {
  Scratch dir("refuse");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh("Mine");
  const auto refused = [&](const std::string& path, const std::string& name,
                           const std::string& prefix,
                           const std::string& needle) {
    const nlohmann::json before = World(*s);
    const uint64_t next = s->nextPartId;
    const auto r = ui::ImportFromProject(*s, {path, {}, name, prefix});
    REQUIRE_FALSE(r.has_value());
    CHECK_THAT(r.error(), ContainsSubstring(needle));
    CHECK(World(*s) == before);
    CHECK(s->nextPartId == next);
    CHECK_FALSE(ui::CanGlobalUndo(*s));
  };
  refused(lob, "Nope", "", "its assemblies are 'Rig' and 'Machine'");
  refused(lob, "Rail", "", "is a part, not an assembly");
  refused(dir.At("none.lob"), "Machine", "", "does not exist");
  refused(lob, "Machine", "--", "no letter or digit");
  // import_parts names this call for the parts only an assembly can bring.
  const auto parts = ui::ImportParts(*s, lob, {"Hose"});
  REQUIRE_FALSE(parts.has_value());
  CHECK_THAT(parts.error(), ContainsSubstring("import_assembly"));

  // A prefix that frees nothing.
  ui::AddPart(*s, "B Rail");
  refused(lob, "Machine", "B ", "already has a document named 'B Rail'");

  // A file edited so that it names a document its project has not.
  const auto edit = [&](const fs::path& file, auto&& change) {
    std::ifstream in(file);
    nlohmann::json j = nlohmann::json::parse(in);
    in.close();
    change(j);
    std::ofstream(file) << j.dump(2);
  };
  const fs::path occ = fs::path(lob) / "assemblies" / "Machine" / "occurrences";
  const fs::path file = fs::directory_iterator(occ)->path();
  edit(file, [](nlohmann::json& j) { j["part_id"] = 999; });
  refused(lob, "Machine", "", "names document 999");
  edit(file, [&](nlohmann::json& j) { j["part_id"] = 9; });

  // A name its own project does not define, and this one does.
  edit(fs::path(lob) / "project.json", [](nlohmann::json& j) {
    nlohmann::json kept = nlohmann::json::array();
    for (const auto& p : j["parameters"])
      if (p["name"] != "gearing")
        kept.push_back(p);
    j["parameters"] = kept;
  });
  s->projectParameters.push_back({"gearing", "9", "", 0.0, {}});
  ui::SyncProjectScope(*s);
  refused(lob, "Rig", "", "'Rig' reads 'gearing'");
}

TEST_CASE("A read made against a project that changed is not landed",
          "[import_assembly][project]") {
  Scratch dir("moved");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  auto read =
      ui::ReadProjectImport({lob, {}, "Machine", {}}, ui::TakeImportTarget(*s));
  REQUIRE(read.has_value());
  ui::AddPart(*s, "Rail"); // the name the read chose
  const nlohmann::json before = World(*s);
  const auto landed = ui::LandProjectImport(*s, std::move(*read));
  REQUIRE_FALSE(landed.has_value());
  CHECK_THAT(landed.error(), ContainsSubstring("call it again"));
  CHECK(World(*s) == before);
}

TEST_CASE("An imported assembly is saved and opened without building "
          "anything again",
          "[import_assembly][project]") {
  Scratch dir("save");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto s = Fresh();
  Import(*s, lob);
  Import(*s, lob);
  const std::string scene = dir.At("scene.lob");
  std::string err;
  REQUIRE(ui::SaveProject(*s, scene, &err));
  fs::remove_all(lob); // copies: the source may go
  auto again = Fresh();
  REQUIRE(ui::OpenProject(*again, scene, &err));
  CHECK(again->openRebuiltParts == 0);
  CheckRig(*again, "", "");
  CheckRig(*again, " 2", "_2");
}

TEST_CASE("A generated part's copy is not the generator's",
          "[import_assembly][project]") {
  Scratch dir("claimed");
  const std::string lob = dir.At("rig.lob");
  SaveRig(lob);
  auto src = Fresh();
  std::string err;
  REQUIRE(ui::OpenProject(*src, lob, &err));
  Part(*src, "Pin")
      .SetGeneratorRaw({{"namespace", "rig"},
                        {"key", "pin"},
                        {"fingerprint", "a"},
                        {"recipe_hash", "b"}});
  REQUIRE(ui::SaveProject(*src, lob, &err));
  auto s = Fresh();
  CHECK(Import(*s, lob).unclaimed.empty());
  const auto second = Import(*s, lob);
  CHECK(second.unclaimed == std::vector<std::string>{"Pin"});
  CHECK(Part(*s, "Pin").Generator().is_object());
  CHECK(Part(*s, "Pin 2").Generator().is_null());
}

TEST_CASE("Every field that holds a document's id is visited",
          "[import_assembly][conventions]") {
  // The ids an import renumbers are the ones docrefs::Visit knows. This
  // finds the fields by how they are declared: a new one is added to the
  // visitor, and then here.
  const std::set<std::string> known = {
      "Occurrence.h: partId", "Occurrence.h: threadPart",
      "Occurrence.h: profilePart", "DerivedFeature.h: sourcePart",
      "HolePatternFeature.h: sourcePart", "OpeningFeature.h: assembly",
      "SweptVolumeFeature.h: assembly", "Document.h: assembly",
      // A session's cache, by the document's instance.
      "Occurrence.h: seatCacheDoc",
      // An occurrence of the same assembly, not a document.
      "OpeningCut.h: part",
      // Stamped on a CAM job's body list, never stored.
      "Feature.h: jobPartId"};
  const std::regex field(
      R"(uint64_t\s+(\w*[pP]art(Id)?|\w*[aA]ssembly(Id)?|\w*[dD]oc(Id|ument)?)\s*[=;,])");
  std::set<std::string> found;
  const fs::path core = fs::path(TestSourceDir()) / "src" / "core";
  std::vector<fs::path> files = {
      core / "Occurrence.h",    core / "Document.h", core / "OpeningCut.h",
      core / "AssemblyCut.h",   core / "Route.h",    core / "Spring.h",
      core / "Configuration.h", core / "Feature.h"};
  for (const char* dir : {"features", "sketch"})
    for (const auto& e : fs::directory_iterator(core / dir))
      if (e.path().extension() == ".h")
        files.push_back(e.path());
  for (const fs::path& f : files) {
    std::ifstream in(f);
    REQUIRE(in);
    std::string line;
    while (std::getline(in, line)) {
      if (const size_t c = line.find("//"); c != std::string::npos)
        line.resize(c);
      std::smatch m;
      if (std::regex_search(line, m, field))
        found.insert(f.filename().string() + ": " + m[1].str());
    }
  }
  CHECK(found == known);
}
