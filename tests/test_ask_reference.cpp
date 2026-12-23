// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Where a selected item was clicked (docs/ui/selection.md#where-it-was-clicked)
// and the line Ask about this makes of it (docs/ui/terminal.md#ask-about-this).
// The click itself, from the pointer to the item, is the GUI suite's
// (`ask/*`): here the item is made as the pipeline makes it.

#include "ui/AskReference.h"

#include "core/Document.h"
#include "core/Measure.h"
#include "core/features/BooleanFeature.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"
#include "ui/SelectionPipeline.h"
#include "ui/TerminalPanel.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <string>

using Catch::Matchers::ContainsSubstring;
using Kind = ui::SelectionItem::Kind;

namespace {

ui::AppState PlateState(const std::string& name = "Plate") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  state.parts[0].name = name;
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Box", glm::vec3(0.0f), 60.0, 40.0, 10.0));
  return state;
}

// The face (or edge) of `body` nearest `at`, as a click there leaves it.
ui::SelectionItem Clicked(const Body& body, const glm::dvec3& at,
                          bool edge = false, uint64_t occurrence = 0,
                          std::vector<uint64_t> path = {}) {
  int best = -1;
  double bestD = 1e9;
  const auto& names = edge ? body.elementMap.edgeNames : body.elementMap.names;
  for (const auto& [i, name] : names)
    if (const auto d = Measure::DistanceToElementAt(body, !edge, i, at, bestD);
        d && *d < bestD) {
      best = i;
      bestD = *d;
    }
  REQUIRE(best >= 0);
  const auto spot = Measure::SpotOn(body, !edge, best, at);
  REQUIRE(spot);
  auto click = std::make_shared<ui::SelectionClick>();
  click->shape = body.shape;
  click->path = std::move(path);
  click->element = {body.createdBy, names.at(best)};
  click->point = spot->point;
  click->normal = spot->normal;
  ui::SelectionItem item;
  item.kind = occurrence != 0 ? Kind::Occurrence
              : edge          ? Kind::Edge
                              : Kind::Face;
  item.id = occurrence;
  if (occurrence == 0)
    item.element = click->element;
  item.click = click;
  return item;
}

bool Near(const glm::dvec3& a, const glm::dvec3& b) {
  return glm::length(a - b) < 1e-6;
}

std::string Line(ui::AppState& state, const ui::SelectionItem& item) {
  std::string why;
  const std::string line = ui::AskReference(state, item, &why);
  INFO(why);
  REQUIRE_FALSE(line.empty());
  return line;
}

// What is left of the line once its quoted parts are taken out must mean
// nothing to a shell, and no part of it may end the line.
void CheckInert(const std::string& line) {
  INFO(line);
  bool quoted = false;
  for (const char c : line) {
    const auto u = static_cast<unsigned char>(c);
    CHECK(u >= 0x20);
    CHECK(u != 0x7F);
    if (c == '\'')
      quoted = !quoted;
    else if (!quoted)
      CHECK(std::string("`$\\\"|&;<>(){}[]*?!#~=^@").find(c) ==
            std::string::npos);
  }
  CHECK_FALSE(quoted);
}

} // namespace

TEST_CASE("a clicked point is on the exact surface, facing outward",
          "[ui][ask]") {
  CylinderFeature cyl("Pin", glm::vec3(0.0f), glm::vec3(0, 0, 1), 5.0, 20.0);
  Document doc;
  doc.AddFeature(std::make_unique<CylinderFeature>(cyl));
  const Body& body = doc.GetBodies()[0];
  // On a chord inside the wall, as the mesh has it.
  const ui::SelectionItem item = Clicked(body, {4.9, 0.0, 7.0});
  CHECK(Near(item.click->point, {5.0, 0.0, 7.0}));
  REQUIRE(item.click->normal);
  CHECK(Near(*item.click->normal, {1.0, 0.0, 0.0}));
}

TEST_CASE("a click on a part answers in the part's frame until an edit",
          "[ui][ask]") {
  ui::AppState state = PlateState();
  const ui::SelectionItem item =
      Clicked(state.document->GetBodies()[0], {50.0, 5.0, 10.0});
  const auto spot = ui::ClickSpotOf(state, item);
  REQUIRE(spot);
  CHECK(Near(spot->at, {50.0, 5.0, 10.0}));
  REQUIRE(spot->normal);
  CHECK(Near(*spot->normal, {0.0, 0.0, 1.0}));
  CHECK(spot->partId == 0);

  // The same item without its click has none, and none is made up.
  ui::SelectionItem listed = item;
  listed.click = nullptr;
  CHECK(listed == item);
  CHECK_FALSE(ui::ClickSpotOf(state, listed));
  std::string why;
  CHECK(ui::AskReference(state, listed, &why).empty());
  CHECK_THAT(why, ContainsSubstring("not clicked"));

  // The plate gets thicker: the name still resolves, the point is not on it.
  auto* box = dynamic_cast<BoxFeature*>(state.document->GetFeature(0));
  REQUIRE(box != nullptr);
  box->depth = 15.0;
  box->height = 45.0;
  state.document->Regenerate();
  CHECK_FALSE(ui::ClickSpotOf(state, item));
  CHECK(ui::AskReference(state, item, &why).empty());
  CHECK_THAT(why, ContainsSubstring("changed"));
}

TEST_CASE("a click in an assembly answers in both frames and follows the part",
          "[ui][ask]") {
  ui::AppState state = PlateState();
  const uint64_t part = state.parts[0].id;
  const size_t sub = ui::AddAssembly(state, "Pair");
  ui::SetActivePart(state, sub);
  Occurrence leaf;
  leaf.partId = part;
  leaf.name = "Second";
  leaf.fixed = true;
  leaf.position = glm::vec3(0.0f, 100.0f, 0.0f);
  const uint64_t inner = state.assembly->AddOccurrence(leaf);
  ui::SetActivePart(state, ui::AddAssembly(state, "Frame"));
  Occurrence direct;
  direct.partId = part;
  direct.name = "Bracket 1";
  direct.fixed = true;
  direct.position = glm::vec3(200.0f, 0.0f, 0.0f);
  const uint64_t directId = state.assembly->AddOccurrence(direct);
  Occurrence unit;
  unit.partId = state.parts[sub].id;
  unit.refKind = OccurrenceRef::Assembly;
  unit.name = "Unit";
  unit.fixed = true;
  unit.position = glm::vec3(0.0f, 0.0f, 50.0f);
  const uint64_t unitId = state.assembly->AddOccurrence(unit);

  const Document* plate =
      ui::OccurrencePartDoc(state, *state.assembly->FindById(directId));
  REQUIRE(plate != nullptr);
  const Body& body = plate->GetBodies()[0];
  const glm::dvec3 at(50.0, 5.0, 10.0);

  const ui::SelectionItem item = Clicked(body, at, false, directId);
  auto spot = ui::ClickSpotOf(state, item);
  REQUIRE(spot);
  CHECK(spot->partId == part);
  CHECK(spot->path.empty());
  CHECK(Near(spot->at, {250.0, 5.0, 10.0}));
  CHECK(Near(spot->atInPart, at));
  const std::string line = Line(state, item);
  CHECK_THAT(line, ContainsSubstring("'Bracket 1' of assembly 'Frame'"));
  CHECK_THAT(line, ContainsSubstring("250, 5, 10 mm in the assembly"));
  CHECK_THAT(line, ContainsSubstring("50, 5, 10 in the part"));
  CheckInert(line);

  // Moved and turned: the point goes with the part it is on.
  Occurrence* moved = state.assembly->FindById(directId);
  moved->position = glm::vec3(0.0f);
  moved->orientation = glm::angleAxis(glm::radians(90.0), glm::dvec3(1, 0, 0));
  spot = ui::ClickSpotOf(state, item);
  REQUIRE(spot);
  CHECK(Near(spot->at, {50.0, -10.0, 5.0}));
  REQUIRE(spot->normal);
  CHECK(Near(*spot->normal, {0.0, -1.0, 0.0}));
  CHECK(Near(*spot->normalInPart, {0.0, 0.0, 1.0}));

  // Inside the sub-assembly: the unit's placement and the leaf's.
  const ui::SelectionItem nested = Clicked(body, at, false, unitId, {inner});
  spot = ui::ClickSpotOf(state, nested);
  REQUIRE(spot);
  CHECK(spot->path == std::vector<uint64_t>{inner});
  CHECK(Near(spot->at, {50.0, 105.0, 60.0}));
  CHECK(Near(spot->atInPart, at));
  CHECK_THAT(Line(state, nested),
             ContainsSubstring("path " + std::to_string(inner)));

  state.assembly->RemoveOccurrence(directId);
  CHECK_FALSE(ui::ClickSpotOf(state, item));
}

TEST_CASE("the line says what was clicked and how big it is", "[ui][ask]") {
  ui::AppState state = PlateState("Bracket");
  const Body& body = state.document->GetBodies()[0];
  const std::string face = Line(state, Clicked(body, {50.0, 5.0, 10.0}));
  CHECK_THAT(face, ContainsSubstring("About the top face of part 'Bracket', "
                                     "60 x 40 mm: part "));
  CHECK_THAT(face,
             ContainsSubstring("clicked at 50, 5, 10 mm, normal 0, 0, 1"));
  CHECK(face.back() == ' ');
  CheckInert(face);
  const std::string edge = Line(state, Clicked(body, {30.0, 0.0, 10.0}, true));
  CHECK_THAT(edge, ContainsSubstring("About the 60 mm edge of part"));
  CHECK_THAT(edge, !ContainsSubstring("normal"));
  CheckInert(edge);

  ui::SelectionItem whole = Clicked(body, {50.0, 5.0, 10.0});
  whole.kind = Kind::Body;
  whole.id = body.createdBy;
  whole.element = {};
  const std::string lump = Line(state, whole);
  CHECK_THAT(lump, ContainsSubstring("60 x 40 x 10 mm"));
  CHECK_THAT(lump, ContainsSubstring("clicked on its top face"));
  CheckInert(lump);
}

TEST_CASE("a hole is a hole and a pin is not, each with its diameter",
          "[ui][ask]") {
  ui::AppState state = PlateState("Bracket");
  Document& doc = *state.document;
  const uint64_t plate = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::vec3(20.0f, 20.0f, -1.0f), glm::vec3(0, 0, 1), 4.0, 12.0));
  const uint64_t tool = doc.GetFeature(1)->GetId();
  doc.AddFeature(std::make_unique<BooleanFeature>("Drill", plate, tool,
                                                  BooleanOp::Subtract));
  REQUIRE(state.document->GetBodies().size() == 1);
  const std::string hole =
      Line(state, Clicked(state.document->GetBodies()[0], {24.0, 20.0, 5.0}));
  CHECK_THAT(hole, ContainsSubstring("About the 8 mm diameter hole of part"));
  CHECK_THAT(hole, ContainsSubstring("normal -1, 0, 0"));
  CheckInert(hole);

  ui::AppState pin = PlateState("Pin");
  pin.document->RemoveFeature(0);
  pin.document->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::vec3(0.0f), glm::vec3(0, 0, 1), 5.0, 20.0));
  CHECK_THAT(Line(pin, Clicked(pin.document->GetBodies()[0], {5.0, 0.0, 7.0})),
             ContainsSubstring("10 mm diameter round face"));
}

TEST_CASE("a name from a project cannot end the line or act in it",
          "[ui][ask]") {
  CHECK(ui::PlainName("Bracket 2.1") == "Bracket 2.1");
  CHECK(ui::PlainName("Fäste høyre") == "Fäste høyre");
  CHECK(ui::PlainName("a\r\nrm -rf x\n") == "a rm -rf x");
  CHECK(ui::PlainName("\x1b[201~\x1b]52;c;QUJD\x07 b") == "201 52cQUJD b");
  CHECK(ui::PlainName("$(touch x);`id`|sh&'\"\\") == "touch xidsh");
  CHECK(ui::PlainName("@/etc/passwd !! #x") == "/etc/passwd x");
  // C1 controls, a right-to-left override, zero-width and invalid bytes.
  CHECK(ui::PlainName("a\xc2\x9b"
                      "b\xe2\x80\xae"
                      "c\xe2\x80\x8b"
                      "d\xff\xfe") == "abcd");
  CHECK(ui::PlainName("\n\x03\x1b") == "unnamed");
  CHECK(ui::PlainName("") == "unnamed");
  CHECK(ui::PlainName(std::string(500, 'x')) == std::string(40, 'x') + "..");

  // In every place a line takes a name from.
  const std::string evil = "x'; touch /tmp/p\r\n\x1b[201~$(id)\xe2\x80\xae";
  ui::AppState state = PlateState(evil);
  CheckInert(Line(state, Clicked(state.document->GetBodies()[0], {50, 5, 10})));
  const uint64_t part = state.parts[0].id;
  ui::SetActivePart(state, ui::AddAssembly(state, evil));
  Occurrence o;
  o.partId = part;
  o.name = evil;
  o.fixed = true;
  const uint64_t id = state.assembly->AddOccurrence(o);
  const Document* doc =
      ui::OccurrencePartDoc(state, *state.assembly->FindById(id));
  ui::SelectionItem item = Clicked(doc->GetBodies()[0], {50, 5, 10}, false, id);
  CheckInert(Line(state, item));
  // An element name outside the naming grammar is not written at all.
  auto click = std::make_shared<ui::SelectionClick>(*item.click);
  click->element.name = evil;
  item.click = click;
  const std::string line = Line(state, item);
  CheckInert(line);
  CHECK_THAT(line, ContainsSubstring("as get_state selection_items gives it"));
}

#ifdef HAVE_TERMINAL
TEST_CASE("nothing types into the terminal while a script drives the GUI",
          "[ui][ask][terminal]") {
  ui::AppState state = PlateState();
  state.remoteInputFrames = 1;
  CHECK_FALSE(ui::TypeIntoTerminal(state, "hello"));
  CHECK(state.terminalRefusedRemote);
  CHECK_FALSE(state.settings.terminalPanel); // nor is the panel turned on
  CHECK(ui::TerminalSessionCount(state) == 0);

  state.remoteInputFrames = 0;
  state.settings.terminalPanel = true;
  CHECK(ui::TypeIntoTerminal(state, "hello")); // starts the shell it needs
  CHECK(ui::TerminalRunning(state));
  ui::ShutdownTerminal(state);
}
#endif
