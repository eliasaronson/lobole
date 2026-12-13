// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Openings (docs/assemblies/routing.md#openings): an assembly cuts a panel
// where a route passes through it, writes the cut into the panel's part as
// one feature, moves it with the route in the same solve, writes nothing
// when nothing moved, and refuses an edit of the feature from the part.

#include "TestPaths.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/Opening.h"
#include "core/features/FrameFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/io/Serialization.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/OpeningActions.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
             glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = glm::normalize(z);
  f->xAxis =
      std::abs(f->zAxis.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  d.AddFeature(std::move(f));
}

// A 10 mm line from a fitting at the origin to a block at `to`, each port
// pointing at the other, and a 3 mm plate across it at x = 150, square to X.
struct Rig {
  ui::AppState state;
  uint64_t fitting = 0, block = 0, plate = 0; // part slots
  uint64_t occFitting = 0, occBlock = 0, occPlate = 0;
  uint64_t route = 0;
  uint64_t asmSlot = 0;

  explicit Rig(glm::dvec3 to = {300, 0, 0}) {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.parts.at(0).name = "Fitting";
    const glm::dvec3 dir = glm::normalize(to);
    AddPort(*state.document, "Outlet", {0, 0, 0}, dir);
    fitting = state.parts.at(0).id;
    ui::AddPart(state, "Block");
    AddPort(*state.document, "Inlet", {0, 0, 0}, -dir);
    block = state.parts.at(1).id;
    ui::AddPart(state, "Plate");
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Sheet", glm::dvec3(0.0), 3.0, 400.0, 200.0));
    plate = state.parts.at(2).id;
    const size_t a = ui::AddAssembly(state, "Car");
    asmSlot = state.parts.at(a).id;
    AssemblyDocument& asmDoc = *state.assembly;
    Occurrence of;
    of.name = "Fitting";
    of.partId = fitting;
    of.fixed = true;
    occFitting = asmDoc.AddOccurrence(of);
    Occurrence ob;
    ob.name = "Block";
    ob.partId = block;
    ob.fixed = true;
    ob.position = to;
    occBlock = asmDoc.AddOccurrence(ob);
    Occurrence op;
    op.name = "Plate";
    op.partId = plate;
    op.fixed = true;
    op.position = {150, -100, -100};
    occPlate = asmDoc.AddOccurrence(op);
    ui::SolveActiveAssembly(state);
    Route line;
    line.name = "Line";
    line.kind = RouteKind::Rigid;
    line.section.odMm = 10.0;
    line.section.wallMm = 1.0;
    line.section.minBendRadiusMm = 30.0;
    RouteNode n1;
    n1.id = 1;
    n1.name = "Outlet";
    n1.kind = RouteNodeKind::Stop;
    n1.at.occurrenceId = occFitting;
    n1.at.anchor.frameId = 1;
    RouteNode n2 = n1;
    n2.id = 2;
    n2.name = "Inlet";
    n2.at.occurrenceId = occBlock;
    line.nodes = {n1, n2};
    std::string why;
    route = ui::AddRoute(state, std::move(line), &why);
    REQUIRE(route != 0);
    INFO(why);
    REQUIRE(state.assembly->FindRouteById(route)->error.empty());
  }

  Document& PlateDoc() { return *ui::PartDocById(state, plate); }
  const OpeningFeature* Feature() {
    for (const auto& f : PlateDoc().GetFeatures())
      if (auto* op = dynamic_cast<const OpeningFeature*>(f.get()))
        return op;
    return nullptr;
  }
  double PlateVolume() {
    double v = 0.0;
    for (const Body& b : PlateDoc().GetBodies())
      v += b.shape.Volume();
    return v;
  }
  Opening Through(double clearance) const {
    Opening o;
    o.name = "Firewall pass";
    o.panelOccurrence = occPlate;
    OpeningThrough t;
    t.route = route;
    o.through = {t};
    o.clearanceMm = clearance;
    return o;
  }
};

// The polygon's area and its extents along the cut plane's two axes.
double Area(const std::vector<glm::dvec2>& pts) {
  double a = 0.0;
  for (size_t i = 0; i < pts.size(); i++) {
    const glm::dvec2& p = pts[i];
    const glm::dvec2& q = pts[(i + 1) % pts.size()];
    a += p.x * q.y - q.x * p.y;
  }
  return std::abs(a) / 2.0;
}

} // namespace

TEST_CASE("A line square through a plate leaves a circle of its diameter "
          "plus twice the clearance",
          "[opening][route]") {
  Rig r;
  const double before = r.PlateVolume();
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  INFO(why);
  REQUIRE(id != 0);
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  CHECK(o.error.empty());
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  CHECK(f->assembly == r.asmSlot);
  REQUIRE(f->cuts.size() == 1);
  const opening::Cut& cut = f->cuts[0];
  REQUIRE(cut.loops.size() == 1);
  REQUIRE(cut.loops[0].circle);
  CHECK_THAT(cut.loops[0].radius, WithinAbs(7.0, 1e-6));
  CHECK_THAT(cut.depthMm, WithinAbs(3.0, 1e-6));
  // At the line, in the plate's frame: (0 or 3, 100, 100).
  const glm::dvec3 centre = cut.plane.From(cut.loops[0].center);
  CHECK_THAT(centre.y, WithinAbs(100.0, 1e-6));
  CHECK_THAT(centre.z, WithinAbs(100.0, 1e-6));
  // The plate lost exactly that cylinder.
  REQUIRE(r.PlateDoc().GetBodies().size() == 1);
  CHECK_THAT(before - r.PlateVolume(), WithinRel(M_PI * 49.0 * 3.0, 1e-4));
  // What the answer reports: one crossing, the gap the cut actually left.
  REQUIRE(o.report != nullptr);
  REQUIRE(o.report->crossings.size() == 1);
  CHECK_THAT(o.report->crossings[0].angleDeg, WithinAbs(0.0, 1e-6));
  REQUIRE(o.report->gapMm[0].has_value());
  CHECK_THAT(*o.report->gapMm[0], WithinAbs(2.0, 1e-3));
}

TEST_CASE("A line at 45 degrees leaves the hull of its ellipses, or the "
          "circle round it",
          "[opening][route]") {
  Rig r({300, 300, 0});
  Opening o = r.Through(2.0);
  o.shape = OpeningShape::Outline;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, o, &why);
  INFO(why);
  REQUIRE(id != 0);
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  REQUIRE(f->cuts.size() == 1);
  REQUIRE(f->cuts[0].loops.size() == 1);
  const opening::Loop& l = f->cuts[0].loops[0];
  REQUIRE_FALSE(l.circle);
  // Radius 7 at 45 degrees: an ellipse 7 / cos 45 by 7 on each face, the
  // two 3 mm apart along the run's lean: the hull of the pair.
  const double major = 7.0 / std::cos(M_PI / 4.0);
  const double want = M_PI * major * 7.0 + 3.0 * 14.0;
  CHECK_THAT(Area(l.points), WithinRel(want, 0.01));
  glm::dvec2 lo(1e9), hi(-1e9);
  for (const glm::dvec2& p : l.points) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  const glm::dvec2 span = hi - lo;
  const double longSpan = std::max(span.x, span.y);
  const double shortSpan = std::min(span.x, span.y);
  CHECK_THAT(longSpan, WithinAbs(2.0 * major + 3.0, 0.05));
  CHECK_THAT(shortSpan, WithinAbs(14.0, 0.05));

  // `round`: the smallest circle round that hull.
  o = *r.state.assembly->FindOpeningById(id);
  o.shape = OpeningShape::Round;
  REQUIRE(ui::SetOpening(r.state, id, o, &why));
  f = r.Feature();
  REQUIRE(f != nullptr);
  REQUIRE(f->cuts[0].loops.size() == 1);
  REQUIRE(f->cuts[0].loops[0].circle);
  CHECK_THAT(f->cuts[0].loops[0].radius,
             WithinAbs((2.0 * major + 3.0) / 2.0, 0.05));
}

TEST_CASE("The opening follows the line in the same solve, and a solve "
          "that moves nothing writes nothing",
          "[opening][route]") {
  Rig r;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  const uint64_t stamp = r.PlateDoc().SaveStamp();
  const uint64_t version = r.PlateDoc().Version();
  ui::SolveActiveAssembly(r.state);
  ui::SolveActiveAssembly(r.state);
  CHECK(r.PlateDoc().SaveStamp() == stamp);
  CHECK(r.PlateDoc().Version() == version);

  // Both ends 20 mm up: the run, and the hole with it.
  r.state.assembly->FindById(r.occFitting)->position.z = 20.0;
  r.state.assembly->FindById(r.occBlock)->position.z = 20.0;
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  CHECK(r.state.assembly->FindRouteById(r.route)->error.empty());
  CHECK(r.state.assembly->FindOpeningById(id)->error.empty());
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  const opening::Cut& cut = f->cuts[0];
  CHECK_THAT(cut.plane.From(cut.loops[0].center).z, WithinAbs(120.0, 1e-6));
  // One regeneration of the plate for the move, none after.
  CHECK(r.PlateDoc().Version() == version + 1);
  const uint64_t moved = r.PlateDoc().Version();
  ui::SolveActiveAssembly(r.state);
  CHECK(r.PlateDoc().Version() == moved);
}

TEST_CASE("A line that no longer crosses errors the opening and leaves its "
          "cut",
          "[opening][route]") {
  Rig r;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  const std::vector<opening::Cut> cuts = r.Feature()->cuts;
  // The plate moved clear of the line, 150 mm up.
  r.state.assembly->FindById(r.occPlate)->position.z = 50.0 + 1.0;
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  CHECK_THAT(o.error, ContainsSubstring("does not cross"));
  CHECK_THAT(o.error, ContainsSubstring("mm from it"));
  REQUIRE(r.Feature() != nullptr);
  CHECK(opening::SameCuts(r.Feature()->cuts, cuts));
}

TEST_CASE("An opening with no clearance anywhere is refused, changing "
          "nothing",
          "[opening][route]") {
  Rig r;
  Opening o = r.Through(0.0);
  o.clearanceMm.reset();
  std::string why;
  CHECK(ui::AddOpening(r.state, o, &why) == 0);
  CHECK_THAT(why, ContainsSubstring("no clearance"));
  CHECK(r.state.assembly->GetOpenings().empty());
  CHECK(r.Feature() == nullptr);
  // The route's own clearance is enough.
  r.state.assembly->FindRouteById(r.route)->clearanceMm = 1.5;
  const uint64_t id = ui::AddOpening(r.state, o, &why);
  INFO(why);
  REQUIRE(id != 0);
  REQUIRE(r.Feature() != nullptr);
  CHECK_THAT(r.Feature()->cuts[0].loops[0].radius, WithinAbs(6.5, 1e-6));
}

TEST_CASE("Something that misses the panel is refused naming its distance",
          "[opening][route]") {
  Rig r;
  r.state.assembly->FindById(r.occPlate)->position = {150, 50, -100};
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  std::string why;
  CHECK(ui::AddOpening(r.state, r.Through(2.0), &why) == 0);
  CHECK_THAT(why, ContainsSubstring("does not cross 'Plate'"));
  CHECK_THAT(why, ContainsSubstring("45 mm"));
  CHECK(r.state.assembly->GetOpenings().empty());
}

TEST_CASE("An edit of the opening's feature from its part is refused; the "
          "assembly's own write is not",
          "[opening][route]") {
  Rig r;
  Document& plate = r.PlateDoc();
  uint64_t before = ui::OpeningFeaturesDigest(plate);
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  CHECK(ui::OpeningEditRefusal(r.state, &plate, before).empty());
  // By hand: a feature changed outside the assembly's write.
  before = ui::OpeningFeaturesDigest(plate);
  auto* f = const_cast<OpeningFeature*>(r.Feature());
  f->cuts[0].loops[0].radius = 9.0;
  plate.Regenerate();
  const std::string refusal = ui::OpeningEditRefusal(r.state, &plate, before);
  CHECK_THAT(refusal, ContainsSubstring("opening 'Firewall pass' (id " +
                                        std::to_string(id) + ") of 'Car'"));
  CHECK_THAT(refusal, ContainsSubstring("set_opening"));
}

TEST_CASE("Removing the opening takes its feature out of the panel, and "
          "undo brings both back",
          "[opening][route]") {
  Rig r;
  const double whole = r.PlateVolume();
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  const double cut = r.PlateVolume();
  REQUIRE(cut < whole);
  REQUIRE(ui::RemoveOpening(r.state, id, &why));
  CHECK(r.Feature() == nullptr);
  CHECK_THAT(r.PlateVolume(), WithinRel(whole, 1e-9));
  REQUIRE(ui::UndoAssembly(r.state));
  CHECK(r.state.assembly->FindOpeningById(id) != nullptr);
  REQUIRE(r.Feature() != nullptr);
  CHECK_THAT(r.PlateVolume(), WithinRel(cut, 1e-6));
}

TEST_CASE("The panel's part opens with its opening and without the "
          "assembly",
          "[opening][route][golden]") {
  Rig r;
  std::string why;
  REQUIRE(ui::AddOpening(r.state, r.Through(2.0), &why) != 0);
  const double cut = r.PlateVolume();
  const auto tmp =
      std::filesystem::temp_directory_path() / "opening_panel_alone.json";
  REQUIRE(DocumentIO::Save(r.PlateDoc(), tmp.string()).has_value());
  auto loaded = DocumentIO::Load(tmp.string());
  REQUIRE(loaded.has_value());
  double v = 0.0;
  for (const Body& b : (*loaded)->GetBodies())
    v += b.shape.Volume();
  CHECK_THAT(v, WithinRel(cut, 1e-6));
  std::filesystem::remove(tmp);
}

TEST_CASE("The opening golden reads as its expect file says",
          "[opening][assembly][golden]") {
  namespace fs = std::filesystem;
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "vNEXT-opening.json";
  fs::path expectPath = golden;
  expectPath.replace_extension(".expect.json");
  nlohmann::json expect;
  std::ifstream(expectPath) >> expect;
  auto loaded = DocumentIO::LoadAssembly(golden.string());
  REQUIRE(loaded.has_value());
  const auto& openings = (*loaded)->GetOpenings();
  REQUIRE(openings.size() == expect.at("openings").size());
  for (size_t i = 0; i < openings.size(); i++) {
    const nlohmann::json& e = expect.at("openings").at(i);
    CHECK(openings[i].id == e.at("id").get<uint64_t>());
    CHECK(openings[i].name == e.at("name").get<std::string>());
    CHECK(openings[i].through.size() == e.at("through").get<size_t>());
    CHECK(opening::ShapeName(openings[i].shape.value_or(OpeningShape::Round)) ==
          e.at("shape").get<std::string>());
  }
  // The writer writes what it read.
  for (const Opening& o : openings)
    CHECK(DocumentIO::OpeningToJson(DocumentIO::OpeningFromJson(
              DocumentIO::OpeningToJson(o))) == DocumentIO::OpeningToJson(o));
}

namespace {

// A box part `size` from its own origin, placed at `at` in the assembly.
uint64_t PlaceBox(Rig& r, const std::string& name, glm::dvec3 at,
                  glm::dvec3 size) {
  const size_t active = static_cast<size_t>(r.state.activePart);
  ui::AddPart(r.state, name);
  r.state.document->AddFeature(std::make_unique<BoxFeature>(
      name, glm::dvec3(0.0), size.x, size.y, size.z));
  const uint64_t slot =
      r.state.parts.at(static_cast<size_t>(r.state.activePart)).id;
  ui::SetActivePart(r.state, active);
  Occurrence o;
  o.name = name;
  o.partId = slot;
  o.fixed = true;
  o.position = at;
  const uint64_t id = r.state.assembly->AddOccurrence(o);
  ui::SolveActiveAssembly(r.state);
  return id;
}

Opening PartThrough(const Rig& r, std::vector<uint64_t> occs,
                    double clearance) {
  Opening o;
  o.panelOccurrence = r.occPlate;
  for (const uint64_t id : occs) {
    OpeningThrough t;
    t.occurrenceId = id;
    o.through.push_back(t);
  }
  o.clearanceMm = clearance;
  return o;
}

} // namespace

TEST_CASE("A part through a plate leaves its section grown by the "
          "clearance, or its box",
          "[opening]") {
  Rig r;
  // 30 x 30 through the plate, square to it: x 140..170 across 150..153.
  const uint64_t bar = PlaceBox(r, "Bar", {140, -10, 0}, {30, 30, 30});
  const double before = r.PlateVolume();
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, PartThrough(r, {bar}, 1.0), &why);
  INFO(why);
  REQUIRE(id != 0);
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  REQUIRE(f->cuts.size() == 1);
  REQUIRE(f->cuts[0].loops.size() == 1);
  const opening::Loop& l = f->cuts[0].loops[0];
  REQUIRE_FALSE(l.circle);
  // The square grown by 1 mm with round corners.
  const double want = 30.0 * 30.0 + 4.0 * 30.0 + M_PI;
  CHECK_THAT(Area(l.points), WithinRel(want, 0.01));
  CHECK_THAT(before - r.PlateVolume(), WithinRel(want * 3.0, 0.01));
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  REQUIRE(o.report != nullptr);
  REQUIRE(o.report->crossings.size() == 1);
  REQUIRE(o.report->gapMm[0].has_value());
  CHECK_THAT(*o.report->gapMm[0], WithinAbs(1.0, 0.1));
  REQUIRE(o.report->measured.size() == 1);
  const opening::Measured& m = o.report->measured[0];
  CHECK_FALSE(m.notch);
  CHECK_THAT(m.openFraction, WithinRel(want / (400.0 * 200.0), 0.02));
  // The bar's nearest plate edge: z from 99 to 131 of 0..200 in the plate,
  // y from 89 to 121 of 0..400: 69 to the top.
  CHECK_THAT(m.webToEdgeMm, WithinAbs(69.0, 0.1));

  Opening rect = o;
  rect.shape = OpeningShape::Rect;
  REQUIRE(ui::SetOpening(r.state, id, rect, &why));
  f = r.Feature();
  REQUIRE(f != nullptr);
  CHECK_THAT(Area(f->cuts[0].loops[0].points), WithinRel(32.0 * 32.0, 0.005));
}

TEST_CASE("Two openings nearer than the web are made one; far apart they "
          "stay two",
          "[opening]") {
  Rig r;
  // Two 10 mm bars 4 mm apart, under the 6 mm web a 3 mm wall gives.
  const uint64_t a = PlaceBox(r, "A", {140, 0, 0}, {30, 10, 10});
  const uint64_t b = PlaceBox(r, "B", {140, 14, 0}, {30, 10, 10});
  std::string why;
  const uint64_t ia = ui::AddOpening(r.state, PartThrough(r, {a}, 1.0), &why);
  REQUIRE(ia != 0);
  const uint64_t ib = ui::AddOpening(r.state, PartThrough(r, {b}, 1.0), &why);
  INFO(why);
  REQUIRE(ib != 0);
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  REQUIRE(f->cuts.size() == 1);
  CHECK(f->cuts[0].loops.size() == 1);
  CHECK(f->cuts[0].openings == std::vector<uint64_t>{ia, ib});
  // The bridge between them filled: wider than the two apart.
  CHECK(Area(f->cuts[0].loops[0].points) >
        2.0 * (10.0 * 10.0 + 4.0 * 10.0 + M_PI));
  // One feature for both.
  int features = 0;
  for (const auto& ft : r.PlateDoc().GetFeatures())
    features += dynamic_cast<const OpeningFeature*>(ft.get()) != nullptr;
  CHECK(features == 1);

  // A web of 1 mm: the 2 mm left between the grown outlines is enough.
  Opening oa = *r.state.assembly->FindOpeningById(ia);
  oa.minWebMm = 1.0;
  REQUIRE(ui::SetOpening(r.state, ia, oa, &why));
  Opening ob = *r.state.assembly->FindOpeningById(ib);
  ob.minWebMm = 1.0;
  REQUIRE(ui::SetOpening(r.state, ib, ob, &why));
  f = r.Feature();
  REQUIRE(f != nullptr);
  CHECK(f->cuts[0].loops.size() == 2);
  const Opening& done = *r.state.assembly->FindOpeningById(ia);
  REQUIRE(done.report != nullptr);
  REQUIRE(done.report->measured.size() == 1);
  REQUIRE(done.report->measured[0].webToOtherMm.has_value());
  CHECK_THAT(*done.report->measured[0].webToOtherMm, WithinAbs(2.0, 0.05));
}

TEST_CASE("A bracket at the plate's edge makes a notch", "[opening]") {
  Rig r;
  // Across the plate's top edge (y = 300 in the assembly).
  const uint64_t br = PlaceBox(r, "Bracket", {140, 290, 50}, {30, 20, 10});
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, PartThrough(r, {br}, 1.0), &why);
  INFO(why);
  REQUIRE(id != 0);
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  REQUIRE(o.report != nullptr);
  REQUIRE(o.report->measured.size() == 1);
  CHECK(o.report->measured[0].notch);
  CHECK_THAT(o.report->measured[0].webToEdgeMm, WithinAbs(0.0, 1e-9));
  // The plate lost what the outline covers inside it: 10 + 1 deep, 12 wide.
  const double whole = 3.0 * 400.0 * 200.0;
  CHECK_THAT(whole - r.PlateVolume(),
             WithinRel((11.0 * 12.0 - 2.0 * (1.0 - M_PI / 4.0)) * 3.0, 0.02));
}

TEST_CASE("A part that only touches the plate is refused naming it",
          "[opening]") {
  Rig r;
  const uint64_t t = PlaceBox(r, "Tab", {153, 0, 0}, {10, 10, 10});
  std::string why;
  CHECK(ui::AddOpening(r.state, PartThrough(r, {t}, 1.0), &why) == 0);
  CHECK_THAT(why, ContainsSubstring("touches 'Plate'"));
  const uint64_t far = PlaceBox(r, "Far", {170, 0, 0}, {10, 10, 10});
  CHECK(ui::AddOpening(r.state, PartThrough(r, {far}, 1.0), &why) == 0);
  CHECK_THAT(why, ContainsSubstring("17 mm from it"));
}

TEST_CASE("A square line with `rect` leaves the square round its circle",
          "[opening][route]") {
  Rig r;
  Opening o = r.Through(2.0);
  o.shape = OpeningShape::Rect;
  std::string why;
  REQUIRE(ui::AddOpening(r.state, o, &why) != 0);
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  const opening::Loop& l = f->cuts[0].loops[0];
  REQUIRE_FALSE(l.circle);
  CHECK_THAT(Area(l.points), WithinRel(14.0 * 14.0, 1e-3));
}

TEST_CASE("A panel placed twice is cut once, and says where else it shows",
          "[opening][route]") {
  Rig r;
  Occurrence twin;
  twin.name = "Plate 2";
  twin.partId = r.plate;
  twin.fixed = true;
  twin.position = {400, -100, -100};
  const uint64_t other = r.state.assembly->AddOccurrence(twin);
  ui::SolveActiveAssembly(r.state);
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  REQUIRE(o.report != nullptr);
  CHECK(o.report->alsoShownBy == std::vector<uint64_t>{other});
  int features = 0;
  for (const auto& ft : r.PlateDoc().GetFeatures())
    features += dynamic_cast<const OpeningFeature*>(ft.get()) != nullptr;
  CHECK(features == 1);
}
