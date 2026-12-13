// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/PartSource.h"
#include "core/PrintAllowance.h"
#include "core/SheetMetal.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/SketchFeature.h"
#include "ui/AppActionsInternal.h" // SlotDrawing
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BearingActions.h"
#include "ui/DocumentSlots.h"
#include "ui/PartSources.h"

#include <BRepAdaptor_Curve.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <filesystem>
#include <nlohmann/json.hpp>

using Catch::Matchers::ContainsSubstring;

// Part sources (docs/assemblies/README.md#part-sources): every BOM row bought
// or made, with what makes it.
namespace {

// A project with one assembly "Rig" left active and nothing in it.
struct Project {
  ui::AppState state;
  Project() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
  }
  // A part tab named `name` built by `build`, placed once in "Rig".
  template <class F> uint64_t Part(const std::string& name, F build) {
    const size_t tab = ui::AddPart(state, name);
    ui::SetActivePart(state, tab);
    build(*state.document);
    REQUIRE(state.document->Regenerate());
    const uint64_t id = state.parts[tab].id;
    ui::SetActivePart(state, Rig());
    Occurrence occ;
    occ.partId = id;
    occ.name = name;
    state.assembly->AddOccurrence(occ);
    return id;
  }
  size_t Rig() {
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].name == "Rig")
        return i;
    return ui::AddAssembly(state, "Rig");
  }
  Document& Doc(uint64_t id) { return *ui::PartDocById(state, id); }
  ui::SourcesReport Check() {
    return ui::CheckSources(state, ui::ComputeBom(state));
  }
  const ui::SourceRowCheck& Row(const ui::SourcesReport& r,
                                const std::string& part) {
    const auto it = std::find_if(
        r.rows.begin(), r.rows.end(),
        [&](const ui::SourceRowCheck& c) { return c.part == part; });
    REQUIRE(it != r.rows.end());
    return *it;
  }
};

void Box(Document& doc) {
  doc.AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 10.0, 10.0, 10.0));
}

partsource::Source Made(partsource::Process p) {
  partsource::Source s;
  s.kind = partsource::Kind::Made;
  s.process = p;
  return s;
}

partsource::Source Bought(std::string vendor, std::string number,
                          std::optional<double> massG = std::nullopt) {
  partsource::Source s;
  s.kind = partsource::Kind::Bought;
  s.vendor = std::move(vendor);
  s.partNumber = std::move(number);
  s.catalogueMassG = massG;
  return s;
}

std::string State(const ui::SourceRowCheck& row, const std::string& what) {
  for (const ui::SourceCheckItem& c : row.checks)
    if (c.what == what)
      return c.state;
  return "absent";
}

// A 100 x 60 aluminium blank with one 20 mm flange bent up its front edge.
uint64_t BentTray(Document& doc) {
  sheet::SheetMetalRules r;
  r.material = "aluminum_6061_t6";
  r.gauge = "1.5mm";
  r.thickness = 1.5;
  doc.SetSheetMetal(r);
  auto sk = std::make_unique<SketchFeature>(
      "Blank",
      SketchPlane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  const std::vector<glm::vec2> pts = {{0, 0}, {100, 0}, {100, 60}, {0, 60}};
  for (size_t i = 0; i < pts.size(); ++i)
    sk->AddEntity(sketch::Line{pts[i], pts[(i + 1) % pts.size()],
                               static_cast<uint32_t>(i + 1)});
  doc.AddFeature(std::move(sk));
  doc.AddFeature(std::make_unique<BaseFlangeFeature>(
      "Base", doc.GetFeature(doc.FeatureCount() - 1)->GetId()));
  const uint64_t base = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  REQUIRE(doc.Regenerate());
  // The front top edge, from (0,0,t) to (100,0,t).
  TopTools_IndexedMapOfShape edges;
  const Body& body = doc.GetBodies()[0];
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, edges);
  ElementRef front;
  for (int i = 1; i <= edges.Extent(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    const gp_Pnt p0 = c.Value(c.FirstParameter());
    const gp_Pnt p1 = c.Value(c.LastParameter());
    const bool along = std::abs(p0.Y()) < 1e-6 && std::abs(p1.Y()) < 1e-6 &&
                       std::abs(p0.Z() - 1.5) < 1e-6 &&
                       std::abs(p1.Z() - 1.5) < 1e-6 &&
                       std::abs(std::abs(p1.X() - p0.X()) - 100.0) < 1e-6;
    if (along)
      if (const std::string* n = body.elementMap.EdgeNameOf(i - 1))
        front = ElementRef{base, *n};
  }
  REQUIRE(front.IsSet());
  doc.AddFeature(std::make_unique<EdgeFlangeFeature>(
      "Wall", std::vector<ElementRef>{front}, 20.0, 90.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
  REQUIRE(!doc.GetBodies()[0].bends.empty());
  return base;
}

} // namespace

TEST_CASE("A standard part is bought under its designation", "[sources][bom]") {
  Project p;
  ui::SetActivePart(p.state, p.Rig());
  std::string error;
  REQUIRE(ui::AddBearing(p.state, "608", {}, {1, 0, 0, 0}, &error) != 0);
  const ui::BomTable bom = ui::ComputeBom(p.state);
  REQUIRE(bom.rows.size() == 1);
  CHECK(bom.rows[0].source == "bought");
  CHECK(bom.rows[0].bought());
  CHECK(bom.rows[0].partNumber == "608");
  const ui::SourcesReport r = ui::CheckSources(p.state, bom);
  CHECK(r.ok);
  CHECK(r.bought == 1);
  REQUIRE(r.rows.size() == 1);
  CHECK(r.rows[0].standard);
  CHECK(State(r.rows[0], "part number") == "pass");
  // What the app cannot see is said, not passed.
  CHECK(State(r.rows[0], "stocked") == "not_checked");
  CHECK(State(r.rows[0], "mass") == "not_checked");
}

TEST_CASE("An unsourced part fails, naming the source it looks like",
          "[sources]") {
  Project p;
  const uint64_t id = p.Part("Bracket", Box);
  p.Doc(id).SetPrintProcess(printfit::Process{"fdm", "petg", std::nullopt});
  ui::SourcesReport r = p.Check();
  CHECK_FALSE(r.ok);
  CHECK(r.unsourced == 1);
  const ui::SourceRowCheck& row = p.Row(r, "Bracket");
  CHECK(row.source == "unsourced"); // never defaulted from the print process
  CHECK_THAT(row.why, ContainsSubstring("unsourced"));
  CHECK_THAT(row.suggest, ContainsSubstring("printed"));
  // Declared, it is made by printing, from the print process it has.
  p.Doc(id).SetPartSource(Made(partsource::Process::Printed));
  r = p.Check();
  CHECK(r.ok);
  CHECK(r.made == 1);
  CHECK_THAT(p.Row(r, "Bracket").output, ContainsSubstring("print process"));
  CHECK(State(p.Row(r, "Bracket"), "printable") == "not_checked");
}

TEST_CASE("A sheet part needs a flat pattern that unfolds",
          "[sources][sheet]") {
  Project p;
  uint64_t base = 0;
  const uint64_t id = p.Part("Tray", [&](Document& d) { base = BentTray(d); });
  p.Doc(id).SetPartSource(Made(partsource::Process::Sheet));
  ui::SourcesReport r = p.Check();
  CHECK_FALSE(r.ok);
  CHECK(State(p.Row(r, "Tray"), "output") == "fail");
  CHECK_THAT(p.Row(r, "Tray").why, ContainsSubstring("FlatPattern"));
  CHECK(ui::ComputeBom(p.state).rows[0].output.empty());

  // Authored suppressed, as the convention is: the check unfolds a copy.
  {
    Document& d = p.Doc(id);
    auto flat = std::make_unique<FlatPatternFeature>("Flat", base);
    flat->SetSuppressed(true);
    d.AddFeature(std::move(flat));
    REQUIRE(d.Regenerate());
    REQUIRE(!d.GetBodies()[0].bends.empty()); // still folded
  }
  r = p.Check();
  INFO(p.Row(r, "Tray").why);
  CHECK(r.ok);
  CHECK(State(p.Row(r, "Tray"), "unfolds") == "pass");
  CHECK_THAT(p.Row(r, "Tray").output, ContainsSubstring("'Flat'"));
  CHECK(State(p.Row(r, "Tray"), "bend rules") == "not_checked");
  // ...and left the document folded: a copy was unfolded, not the part.
  CHECK(!p.Doc(id).GetBodies()[0].bends.empty());
  CHECK(p.Doc(id).GetBodies()[0].bends[0].flat == false);
}

TEST_CASE("A bought part passes with a part number; a catalogue mass is held",
          "[sources]") {
  Project p;
  const uint64_t id = p.Part("Motor", [](Document& d) {
    Box(d);
    MassOverride o;
    o.massG = 50.0;
    d.GetFeature(0)->SetMassOverride(o);
  });
  p.Doc(id).SetPartSource(Bought("Acme", "M-100"));
  ui::SourcesReport r = p.Check();
  CHECK(r.ok);
  CHECK(State(p.Row(r, "Motor"), "mass") == "not_checked");
  const ui::BomTable bom = ui::ComputeBom(p.state);
  CHECK(bom.rows[0].vendor == "Acme");
  CHECK(bom.rows[0].partNumber == "M-100");

  p.Doc(id).SetPartSource(Bought("Acme", "M-100", 50.5)); // 1 % off
  r = p.Check();
  CHECK(r.ok);
  CHECK(State(p.Row(r, "Motor"), "mass") == "pass");

  p.Doc(id).SetPartSource(Bought("Acme", "M-100", 60.0)); // 17 % off
  r = p.Check();
  CHECK_FALSE(r.ok);
  CHECK(State(p.Row(r, "Motor"), "mass") == "fail");
  CHECK_THAT(p.Row(r, "Motor").why, ContainsSubstring("catalogue"));
}

TEST_CASE("A machined part is made from a CAM job or a drawing", "[sources]") {
  Project p;
  const uint64_t id = p.Part("Upright", Box);
  p.Doc(id).SetPartSource(Made(partsource::Process::Machined));
  CHECK_FALSE(p.Check().ok);
  const size_t tab = ui::AddDrawing(p.state, "Upright drawing");
  DrawingView view;
  view.id = 1;
  view.sourceDocId = id;
  ui::SlotDrawing(p.state, tab)->GetViews().push_back(view);
  ui::SetActivePart(p.state, p.Rig());
  const ui::SourcesReport r = p.Check();
  CHECK(r.ok);
  CHECK_THAT(p.Row(r, "Upright").output,
             ContainsSubstring("drawing 'Upright drawing'"));
  CHECK(State(p.Row(r, "Upright"), "verified") == "not_checked");
}

TEST_CASE("A source is refused naming what is accepted, and is saved",
          "[sources][serialization]") {
  using partsource::FromJson;
  CHECK_THROWS_WITH(
      FromJson(nlohmann::json{{"kind", "made"}, {"process", "milled"}}),
      ContainsSubstring("tube, sheet, machined, turned, printed, layup, "
                        "cast, weldment"));
  CHECK_THROWS_WITH(FromJson(nlohmann::json{{"kind", "boughten"}}),
                    ContainsSubstring("bought, made"));
  CHECK_THROWS_WITH(
      FromJson(nlohmann::json{{"kind", "bought"}, {"vendor", "Acme"}}),
      ContainsSubstring("part_number"));
  CHECK_THROWS_WITH(FromJson(nlohmann::json{{"kind", "made"},
                                            {"process", "cast"},
                                            {"vendor", "Acme"}}),
                    ContainsSubstring("'vendor'"));
  CHECK_FALSE(partsource::Refusal(Bought("", "X")).empty());

  Document doc;
  Box(doc);
  REQUIRE(doc.Regenerate());
  const uint64_t version = doc.Version();
  const uint64_t stamp = doc.SaveStamp();
  doc.SetPartSource(Bought("Acme", "M-100", 42.0));
  CHECK(doc.Version() == version); // drives no geometry
  CHECK(doc.SaveStamp() != stamp); // ...and is saved all the same
  const std::string path =
      (std::filesystem::temp_directory_path() / "part-source-roundtrip.json")
          .string();
  REQUIRE(testio::Save(doc, path));
  auto back = testio::Load(path);
  REQUIRE(back);
  CHECK(back->PartSource() == doc.PartSource());
  // An unsourced part writes no key at all.
  Document plain;
  Box(plain);
  REQUIRE(plain.Regenerate());
  REQUIRE(testio::Save(plain, path));
  auto again = testio::Load(path);
  REQUIRE(again);
  CHECK_FALSE(again->PartSource().IsSet());
  std::filesystem::remove(path);
}

TEST_CASE("The BOM CSV carries the source columns", "[sources][bom]") {
  Project p;
  const uint64_t id = p.Part("Bracket", Box);
  p.Doc(id).SetPartSource(Bought("Acme, Inc.", "B-7"));
  p.Part("Plate", Box);
  const std::string csv = ui::BomToCsv(ui::ComputeBom(p.state));
  std::vector<std::string> lines;
  for (size_t at = 0, nl; (nl = csv.find('\n', at)) != std::string::npos;
       at = nl + 1)
    lines.push_back(csv.substr(at, nl - at));
  REQUIRE(lines.size() == 4); // header, two rows, the total
  CHECK_THAT(lines[0],
             ContainsSubstring("designation,source,vendor,part_number,"
                               "process,output,material"));
  CHECK_THAT(lines[1], ContainsSubstring(",bought,\"Acme, Inc.\",B-7,,"));
  CHECK_THAT(lines[2], ContainsSubstring(",unsourced,,,,,"));
  // Every line as many columns as the header (a quoted comma is one).
  const auto columns = [](const std::string& line) {
    size_t n = 1;
    bool quoted = false;
    for (char c : line) {
      if (c == '"')
        quoted = !quoted;
      else if (c == ',' && !quoted)
        n++;
    }
    return n;
  };
  for (const std::string& line : lines) {
    INFO(line);
    CHECK(columns(line) == columns(lines[0]));
  }
}

// A sourced requirement keys on this stamp
// (docs/assemblies/README.md#part-sources), and the key is saved with its
// evidence: it must name the parts' content, not the session's instance and
// version counters, or the row opens stale on every reopen. Two sessions that
// built the same project stamp alike, and an edit to a part moves the stamp.
TEST_CASE("The sources stamp is the same in another session",
          "[sources][hash]") {
  const auto build = [](Project& p) {
    const uint64_t id = p.Part("Block", Box);
    p.Doc(id).SetPartSource(Made(partsource::Process::Machined));
    return id;
  };
  Project one;
  Project other;
  build(one);
  const uint64_t id = build(other);
  CHECK(ui::SourcesStamp(one.state) == ui::SourcesStamp(other.state));

  const uint64_t before = ui::SourcesStamp(other.state);
  other.Doc(id).AddFeature(
      std::make_unique<BoxFeature>("More", glm::dvec3(20.0), 5.0, 5.0, 5.0));
  REQUIRE(other.Doc(id).Regenerate());
  CHECK(ui::SourcesStamp(other.state) != before);
}
