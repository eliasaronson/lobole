// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Openings (docs/assemblies/routing.md#openings): an assembly cuts a panel
// where a route passes through it, writes the cut into the panel's part as
// one feature, moves it with the route in the same solve, writes nothing
// when nothing moved, and refuses an edit of the feature from the part.

#include "TestPaths.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Opening.h"
#include "core/RouteField.h"
#include "core/RouteSolve.h"
#include "core/SheetMetal.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/FlatPatternFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/OpeningFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/ExportDxf.h"
#include "core/io/Serialization.h"
#include "remote/RemoteRouting.h"
#include "remote/RpcParams.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/OpeningActions.h"
#include "ui/ProjectActions.h"
#include "ui/RouteActions.h"
#include "ui/SimulationActions.h"

#include <BRepAdaptor_Curve.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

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

TEST_CASE("A panel opened from its saved geometry has its history rebuilt "
          "once for its openings, not at every solve",
          "[opening][route]") {
  // A baked open seeds the panel's regeneration cache with its tip alone,
  // so the bodies the opening is cut from (the history up to its feature)
  // are rebuilt on a copy. Each route edit ends in SyncOpenings, and on a
  // car that rebuild cost seconds a call while it was made again each time.
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() / "opening_rebuilt_once.lob";
  std::vector<opening::Cut> cuts;
  double volume = 0.0;
  {
    Rig r;
    std::string why;
    REQUIRE(ui::AddOpening(r.state, r.Through(2.0), &why) != 0);
    cuts = r.Feature()->cuts;
    volume = r.PlateVolume();
    fs::remove_all(path);
    REQUIRE(ui::SaveProject(r.state, path.string(), &why));
  }
  ui::AppState state;
  std::string why;
  REQUIRE(ui::OpenProject(state, path.string(), &why));
  INFO(why);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == ui::DocKind::Assembly)
      ui::SetActivePart(state, i);
  REQUIRE(state.assembly);
  ui::SolveActiveAssembly(state);
  const uint64_t slot = ui::ActiveSlotId(state);
  const size_t before = BodiesBeforeRebuilds();
  for (int k = 0; k < 4; k++)
    (void)ui::SyncOpenings(state, *state.assembly, slot);
  // Once at most (the open's own solve may have made it already), not
  // once a sync.
  CHECK(BodiesBeforeRebuilds() - before <= 1);
  // The same cut from the kept bodies as from the rebuilt ones.
  const Document* plate = nullptr;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].name == "Plate")
      plate = ui::SlotDoc(state, i);
  REQUIRE(plate != nullptr);
  const OpeningFeature* f = nullptr;
  for (const auto& feat : plate->GetFeatures())
    if (auto* op = dynamic_cast<const OpeningFeature*>(feat.get()))
      f = op;
  REQUIRE(f != nullptr);
  CHECK(opening::SameCuts(f->cuts, cuts));
  double v = 0.0;
  for (const Body& b : plate->GetBodies())
    v += b.shape.Volume();
  CHECK_THAT(v, WithinRel(volume, 1e-9));
  CHECK(state.assembly->GetOpenings().front().error.empty());
  fs::remove_all(path);
}

TEST_CASE("A route keeping a clearance past a panel's opening is not solved "
          "again when the project opens",
          "[opening][route]") {
  // A route keeping a clearance is measured against the panel as it was
  // before its openings, keyed by that history. A part opened from its saved
  // geometry has none of it in its regeneration cache, and the route was
  // measured against the cut panel under another key: every route near a
  // panel was solved again at every open.
  namespace fs = std::filesystem;
  const fs::path path =
      fs::temp_directory_path() / "opening_route_reopened.lob";
  {
    Rig r;
    Route line = *r.state.assembly->FindRouteById(r.route);
    line.clearanceMm = 1.0;
    std::string why;
    REQUIRE(ui::SetRoute(r.state, r.route, line, &why));
    REQUIRE(ui::AddOpening(r.state, r.Through(2.0), &why) != 0);
    REQUIRE(r.state.assembly->FindRouteById(r.route)->error.empty());
    fs::remove_all(path);
    REQUIRE(ui::SaveProject(r.state, path.string(), &why));
  }
  ui::AppState state;
  std::string why;
  const uint64_t before = route::BuildCount();
  REQUIRE(ui::OpenProject(state, path.string(), &why));
  INFO(why);
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == ui::DocKind::Assembly)
      ui::SetActivePart(state, i);
  REQUIRE(state.assembly);
  ui::SolveActiveAssembly(state);
  CHECK(route::BuildCount() - before == 0);
  const Route& r = state.assembly->GetRoutes().front();
  CHECK(r.error.empty());
  REQUIRE(r.solved);
  fs::remove_all(path);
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

TEST_CASE("The opening goldens read as their expect files say",
          "[opening][assembly][golden]") {
  namespace fs = std::filesystem;
  for (const char* name :
       {"v283-opening.json", "v284-opening-allowance.json"}) {
    INFO(name);
    const fs::path golden =
        fs::path(TestSourceDir()) / "tests" / "golden" / "assembly" / name;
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
      const Opening& o = openings[i];
      CHECK(o.id == e.at("id").get<uint64_t>());
      CHECK(o.name == e.at("name").get<std::string>());
      CHECK(o.through.size() == e.at("through").get<size_t>());
      CHECK(opening::ShapeName(o.shape.value_or(OpeningShape::Round)) ==
            e.at("shape").get<std::string>());
      // v284: over a study, and an allowance
      CHECK(o.study == e.value("study", uint64_t{0}));
      CHECK(o.allowance.has_value() == e.contains("allowance"));
      if (o.allowance) {
        CHECK(opening::AllowanceName(o.allowance->kind) ==
              e.at("allowance").get<std::string>());
        CHECK(o.allowance->part == e.value("allowance_part", uint64_t{0}));
        CHECK(o.allowance->mm.has_value() == e.contains("allowance_mm"));
        if (o.allowance->mm)
          CHECK(*o.allowance->mm == e.at("allowance_mm").get<double>());
      }
    }
    // The writer writes what it read.
    for (const Opening& o : openings)
      CHECK(DocumentIO::OpeningToJson(DocumentIO::OpeningFromJson(
                DocumentIO::OpeningToJson(o))) == DocumentIO::OpeningToJson(o));
  }
}

TEST_CASE("A Frame's panel_hole_mm round-trips, and one no wider than its "
          "bore is refused",
          "[opening][golden]") {
  FrameFeature f("Seat", FrameKind::Explicit);
  FrameRoute fr;
  fr.boreMm = ExprValue{12.0};
  fr.panelHoleMm = ExprValue{20.0};
  f.route = fr;
  const nlohmann::json j = DocumentIO::FeatureToJson(f);
  CHECK(j.at("route").at("panel_hole_mm").get<double>() == 20.0);
  auto back = DocumentIO::FeatureFromJson(j);
  const auto* g = dynamic_cast<const FrameFeature*>(back.get());
  REQUIRE(g != nullptr);
  REQUIRE(g->route);
  REQUIRE(g->route->panelHoleMm);
  CHECK(g->route->panelHoleMm->value == 20.0);
  nlohmann::json bad = j;
  bad["route"]["panel_hole_mm"] = 10.0;
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("wider than its bore_mm"));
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

TEST_CASE("A part through a wall with no face to either side is refused, not "
          "cut to the panel's ends",
          "[opening]") {
  // A bar across a 400 mm round rod: the only flat pair on its line is the
  // rod's two ends, which it reaches neither of.
  Rig r;
  const size_t active = static_cast<size_t>(r.state.activePart);
  ui::AddPart(r.state, "Rod");
  r.state.document->AddFeature(std::make_unique<CylinderFeature>(
      "Rod", glm::dvec3(0.0), glm::dvec3(0, 0, 1), 20.0, 400.0));
  Occurrence o;
  o.name = "Rod";
  o.partId = r.state.parts.at(static_cast<size_t>(r.state.activePart)).id;
  o.fixed = true;
  o.position = {150, 0, 100};
  ui::SetActivePart(r.state, active);
  const uint64_t rod = r.state.assembly->AddOccurrence(o);
  const uint64_t bar = PlaceBox(r, "Bar", {100, -5, 250}, {100, 10, 10});
  Opening through = PartThrough(r, {bar}, 1.0);
  through.panelOccurrence = rod;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, through, &why);
  CHECK(id == 0);
  CHECK_THAT(why, ContainsSubstring("not a flat wall"));
}

TEST_CASE("An open's reports are made for a whole panel at once", "[opening]") {
  Rig r;
  const uint64_t a = PlaceBox(r, "A", {140, -60, 0}, {30, 10, 10});
  const uint64_t b = PlaceBox(r, "B", {140, 60, 0}, {30, 10, 10});
  std::string why;
  const uint64_t ia = ui::AddOpening(r.state, PartThrough(r, {a}, 1.0), &why);
  const uint64_t ib = ui::AddOpening(r.state, PartThrough(r, {b}, 1.0), &why);
  INFO(why);
  REQUIRE((ia != 0 && ib != 0));
  // as an open leaves them: current, and their reports not made
  Opening* oa = r.state.assembly->FindOpeningById(ia);
  Opening* ob = r.state.assembly->FindOpeningById(ib);
  oa->report.reset();
  ob->report.reset();
  ui::EnsureOpeningReport(r.state, *r.state.assembly, r.asmSlot, *oa);
  REQUIRE(oa->report != nullptr);
  REQUIRE(ob->report != nullptr);
  for (const Opening* o : {oa, ob}) {
    REQUIRE(o->report->crossings.size() == 1);
    REQUIRE(o->report->gapMm[0].has_value());
    CHECK_THAT(*o->report->gapMm[0], WithinAbs(1.0, 0.1));
  }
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

namespace {

constexpr double kT = 1.5;

// A 100 x 60 x 1.5 aluminium blank in XY with a 20 mm wall bent up along
// its y = 0 edge (tests/test_normal_cut.cpp's): the sheet's base id.
uint64_t SheetPan(Document& doc) {
  sheet::SheetMetalRules r;
  r.material = "aluminum_6061_t6";
  r.gauge = "1.5mm";
  r.thickness = kT;
  r.bendRadius = 1.5 * kT; // stated: the table's own is 1.92 t
  doc.SetSheetMetal(r);
  auto sk = std::make_unique<SketchFeature>(
      "Blank",
      SketchPlane(glm::vec3(0, 0, 0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  sk->AddEntity(sketch::Line{{0, 0}, {100, 0}, 1});
  sk->AddEntity(sketch::Line{{100, 0}, {100, 60}, 2});
  sk->AddEntity(sketch::Line{{100, 60}, {0, 60}, 3});
  sk->AddEntity(sketch::Line{{0, 60}, {0, 0}, 4});
  doc.AddFeature(std::move(sk));
  doc.AddFeature(std::make_unique<BaseFlangeFeature>(
      "Base", doc.GetFeature(doc.FeatureCount() - 1)->GetId()));
  const uint64_t base = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  TopTools_IndexedMapOfShape edges;
  const Body& body = doc.GetBodies()[0];
  TopExp::MapShapes(body.shape.GetShape(), TopAbs_EDGE, edges);
  std::string name;
  for (int i = 1; i <= edges.Extent() && name.empty(); ++i) {
    BRepAdaptor_Curve c(TopoDS::Edge(edges(i)));
    const gp_Pnt a = c.Value(c.FirstParameter());
    const gp_Pnt b = c.Value(c.LastParameter());
    if (c.GetType() == GeomAbs_Line && std::abs(a.Y()) < 1e-6 &&
        std::abs(b.Y()) < 1e-6 && std::abs(a.Z() - kT) < 1e-6 &&
        std::abs(b.Z() - kT) < 1e-6)
      if (const std::string* n = body.elementMap.EdgeNameOf(i - 1))
        name = *n;
  }
  REQUIRE_FALSE(name.empty());
  auto f = std::make_unique<EdgeFlangeFeature>(
      "Wall", std::vector<ElementRef>{ElementRef{base, name}}, 20.0, 90.0);
  f->position = FlangePosition::BendOutside;
  doc.AddFeature(std::move(f));
  REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
  return base;
}

size_t Count(const std::string& text, const std::string& needle) {
  size_t n = 0;
  for (size_t at = text.find(needle); at != std::string::npos;
       at = text.find(needle, at + 1))
    n++;
  return n;
}

} // namespace

TEST_CASE("An opening through a sheet-metal panel is in its flat pattern "
          "and its DXF",
          "[opening][route][sheetmetal]") {
  // The line straight up through the pan's base, 50 x 30 in from its corner.
  Rig r({0, 0, 300});
  const size_t asmIndex = static_cast<size_t>(r.state.activePart);
  ui::AddPart(r.state, "Pan");
  Document& pan = *r.state.document;
  const uint64_t base = SheetPan(pan);
  pan.AddFeature(std::make_unique<FlatPatternFeature>("Flat", base));
  REQUIRE(pan.GetFeature(pan.FeatureCount() - 1)->GetError().empty());
  const double flatWhole = pan.GetBodies()[0].shape.Volume();
  const uint64_t panSlot =
      r.state.parts.at(static_cast<size_t>(r.state.activePart)).id;
  ui::SetActivePart(r.state, asmIndex);
  Occurrence o;
  o.name = "Pan";
  o.partId = panSlot;
  o.fixed = true;
  o.position = {-50, -30, 150};
  const uint64_t occ = r.state.assembly->AddOccurrence(o);
  ui::SolveActiveAssembly(r.state);

  Opening op = r.Through(2.0);
  op.panelOccurrence = occ;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, op, &why);
  INFO(why);
  REQUIRE(id != 0);
  Document& part = *ui::PartDocById(r.state, panSlot);
  // Before the flat pattern, which stays last.
  REQUIRE(part.FeatureCount() == 5);
  CHECK(dynamic_cast<const OpeningFeature*>(part.GetFeature(3)) != nullptr);
  CHECK(dynamic_cast<const FlatPatternFeature*>(part.GetFeature(4)) != nullptr);
  for (size_t i = 0; i < part.FeatureCount(); i++) {
    INFO(part.GetFeature(i)->GetName());
    CHECK(part.GetFeature(i)->GetError().empty());
  }
  // The flat blank lost the hole, through its thickness.
  const Body& flat = part.GetBodies()[0];
  CHECK_THAT(flatWhole - flat.shape.Volume(),
             WithinRel(M_PI * 49.0 * kT, 1e-3));
  CHECK(flat.bends.size() == 1);
  // And the DXF draws it.
  const auto path = std::filesystem::temp_directory_path() / "opening_pan.dxf";
  REQUIRE(
      dxf::WriteFlatPattern({flat.shape, flat.bends}, path.string()).empty());
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  std::filesystem::remove(path);
  CHECK(Count(text.str(), "CIRCLE\n") == 1);
}

TEST_CASE("A crossing at a sheet's bend is refused naming the bend",
          "[opening][sheetmetal]") {
  Document pan;
  SheetPan(pan);
  const Body& body = pan.GetBodies()[0];
  REQUIRE(body.bends.size() == 1);
  const BendRegion& b = body.bends[0];
  opening::Ask ask;
  ask.panel = body.shape;
  ask.panelName = "Pan";
  ask.clearanceMm = 1.0;
  ask.sheetThicknessMm = kT;
  opening::Bend nb;
  nb.name = "Wall";
  nb.axisOrigin = b.axisOrigin;
  nb.axisDir = b.axisDir;
  nb.radiusMm = b.radius;
  ask.bends = {nb};
  // Lines through the bend's axis, square to it, every 15 degrees round:
  // those that meet the bend's metal cross it there.
  const glm::dvec3 d = glm::normalize(b.axisDir);
  const glm::dvec3 u = glm::normalize(glm::cross(
      d, std::abs(d.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0)));
  const glm::dvec3 v = glm::cross(d, u);
  const glm::dvec3 at =
      b.axisOrigin + d * (50.0 - glm::dot(b.axisOrigin, d)); // mid-width
  int refused = 0;
  for (int k = 0; k < 24; k++) {
    const double a = k * M_PI / 12.0;
    const glm::dvec3 dir = std::cos(a) * u + std::sin(a) * v;
    opening::Passing p;
    p.what = "the line";
    p.radiusMm = 1.0;
    p.lines = {{at - dir * 50.0, at, at + dir * 50.0}};
    ask.passing = {p};
    const opening::Solved s = opening::Build(ask);
    if (s.error.find("at the bend 'Wall'") != std::string::npos)
      refused++;
  }
  CHECK(refused > 0);
}

TEST_CASE("A route through its own opening is not measured against the "
          "panel where it crosses, and is elsewhere",
          "[opening][route][route_field]") {
  auto plate = std::make_unique<Document>();
  plate->AddFeature(std::make_unique<BoxFeature>("Sheet", glm::dvec3(0.0), 3.0,
                                                 200.0, 200.0));
  AssemblyDocument a;
  Occurrence po;
  po.name = "Plate";
  po.partId = 1;
  po.fixed = true;
  po.position = {150, -100, -100};
  const uint64_t occ = a.AddOccurrence(po);
  const assembly::PartResolver parts = [&](uint64_t id,
                                           uint64_t) -> const Document* {
    return id == 1 ? plate.get() : nullptr;
  };
  route::Reach all;
  route::Box everywhere;
  everywhere.Add(glm::dvec3(-1e4));
  everywhere.Add(glm::dvec3(1e4));
  all.boxes = {everywhere};
  Route line;
  line.id = 9;
  const auto probes = [](std::vector<glm::dvec3> corners) {
    std::vector<route::Probe> pts;
    for (size_t i = 0; i + 1 < corners.size(); i++) {
      const glm::dvec3 d = corners[i + 1] - corners[i];
      const int n = static_cast<int>(std::ceil(glm::length(d)));
      for (int k = 0; k < n; k++)
        pts.push_back({corners[i] + d * (double(k) / n), 5.0});
    }
    pts.push_back({corners.back(), 5.0});
    return pts;
  };
  const auto square = probes({{0, 0, 0}, {300, 0, 0}});
  // Through, then along the plate 7 mm off its far face: 2 mm of gap.
  const auto along = probes({{0, 0, 0}, {160, 0, 0}, {160, 80, 0}});

  const route::Leaves before(a, parts, nullptr);
  const uint64_t keyBefore = before.Key(all);
  {
    const auto field = before.Take(all);
    const auto own = field->Own(line);
    CHECK(own == std::vector<char>{0});
    const route::FieldGap g = field->Least(square, 3.0, own);
    CHECK(g.any);
    CHECK(g.inside);
  }

  Opening o;
  o.id = 20;
  o.panelOccurrence = occ;
  OpeningThrough t;
  t.route = 9;
  o.through = {t};
  a.GetOpenings().push_back(o);
  const route::Leaves with(a, parts, nullptr);
  const auto field = with.Take(all);
  const auto own = field->Own(line);
  CHECK(own == std::vector<char>{2});
  CHECK_FALSE(field->Least(square, 3.0, own).any);
  const route::FieldGap g = field->Least(along, 3.0, own);
  REQUIRE(g.any);
  CHECK(g.body == "Plate");
  CHECK_THAT(g.gapMm, WithinAbs(2.0, 0.05));
  CHECK(g.at.y > 1.0); // on the leg along the plate, past the crossing
  // The key moved with the opening, and does not move with its cut.
  const uint64_t keyWith = with.Key(all);
  CHECK(keyWith != keyBefore);
  auto cut = std::make_unique<OpeningFeature>("Openings (test)");
  cut->assembly = 1;
  cut->bodyId = plate->GetFeature(0)->GetId();
  opening::Cut c;
  c.plane.origin = {0, 100, 100};
  c.plane.normal = {-1, 0, 0};
  c.plane.xDir = {0, 0, 1};
  c.depthMm = 3.0;
  opening::Loop l;
  l.circle = true;
  l.radius = 7.0;
  c.loops = {l};
  c.openings = {20};
  cut->cuts = {c};
  plate->AddFeature(std::move(cut));
  REQUIRE(plate->GetFeature(1)->GetError().empty());
  const route::Leaves cutLeaves(a, parts, nullptr);
  CHECK(cutLeaves.Key(all) == keyWith);
}

TEST_CASE("A route through its own opening is not measured against a sheet "
          "thinner than the probes' step, nor one it crosses beside a stop",
          "[opening][route][route_field]") {
  // Sheets 0.5 and 1.5 mm thick stand between two probes 2 mm apart: none
  // is inside the metal, and the hose was measured as running through it.
  const double thick = GENERATE(0.5, 1.5);
  CAPTURE(thick);
  auto plate = std::make_unique<Document>();
  plate->AddFeature(std::make_unique<BoxFeature>("Sheet", glm::dvec3(0.0),
                                                 thick, 200.0, 200.0));
  AssemblyDocument a;
  Occurrence po;
  po.name = "Skirt";
  po.partId = 1;
  po.fixed = true;
  po.position = {150.2, -100, -100};
  Opening o;
  o.id = 20;
  o.panelOccurrence = a.AddOccurrence(po);
  OpeningThrough t;
  t.route = 9;
  o.through = {t};
  a.GetOpenings().push_back(o);
  const assembly::PartResolver parts = [&](uint64_t id,
                                           uint64_t) -> const Document* {
    return id == 1 ? plate.get() : nullptr;
  };
  route::Box everywhere;
  everywhere.Add(glm::dvec3(-1e4));
  everywhere.Add(glm::dvec3(1e4));
  route::Reach all;
  all.boxes = {everywhere};
  const auto field = route::Leaves(a, parts, nullptr).Take(all);
  Route line;
  line.id = 9;
  const auto own = field->Own(line);
  REQUIRE(own == std::vector<char>{2});

  // Straight through, a probe each 2 mm, none in the metal.
  std::vector<route::Probe> through;
  for (int k = 0; k <= 150; k++)
    through.push_back({.p = {2.0 * k, 0, 0}, .radius = 5.0});
  through.front().first = true;
  CHECK_FALSE(field->Least(through, 5.0, own).any);
  // One probe at a time, as the live preview asks: the stretch is told by
  // the whole run.
  const auto passed = field->Passed(through, 5.0, own);
  REQUIRE(passed.size() == 1);
  REQUIRE(passed[0].size() == through.size());
  CHECK(passed[0][75] != 0);
  CHECK(passed[0][0] == 0);

  // It ends at a stop 6 mm behind the sheet: nothing is measured near the
  // stop, the crossing among it, and the run before it is not in the metal.
  std::vector<route::Probe> ends;
  for (int k = 0; k <= 78; k++)
    ends.push_back({.p = {2.0 * k, 0, 0}, .radius = 5.0, .measured = k <= 73});
  ends.front().first = true;
  CHECK_FALSE(field->Least(ends, 5.0, own).any);

  // The same as a built run is read: the stop 6 mm behind the sheet keeps
  // the crossing out of what is measured.
  route::Solved run;
  route::Solved::Branch b;
  b.diameterMm = 10.0;
  b.nodes = {1, 2};
  b.nodeS = {0.0, 156.0};
  for (int k = 0; k <= 78; k++) {
    b.samples.push_back({2.0 * k, 0, 0});
    b.sampleS.push_back(2.0 * k);
  }
  run.branches = {b};
  route::ResolvedNode stop;
  stop.id = 2;
  stop.stop = true;
  stop.at = {156, 0, 0};
  stop.stubMm = 2.0;
  CHECK_FALSE(field->Worst(line, run, {stop}, 5.0).any);

  // Two branches, one ending before the sheet and the next starting behind
  // it, pass no opening between them: the first lies against the sheet.
  std::vector<route::Probe> two;
  for (int k = 0; k <= 74; k++)
    two.push_back({.p = {2.0 * k, 0, 0}, .radius = 5.0});
  for (int k = 0; k <= 10; k++)
    two.push_back({.p = {180.0, 2.0 * k, 0}, .radius = 5.0});
  two.front().first = two[75].first = true;
  const route::FieldGap g = field->Least(two, 5.0, own);
  REQUIRE(g.any);
  CHECK_THAT(g.gapMm, WithinAbs(2.2 - 5.0, 0.05));
}

// --- over a motion study
// (docs/assemblies/routing.md#an-opening-over-a-motion)

TEST_CASE("Unite sweeps each sample's region to the next and keeps a face "
          "nothing moved on",
          "[opening]") {
  const auto square = [](glm::dvec2 lo, double size) {
    opening::Crossing c;
    c.plane.origin = {0, 0, 0};
    c.plane.normal = {-1, 0, 0};
    c.plane.xDir = {0, 1, 0};
    c.thicknessMm = 3.0;
    c.shape = OpeningShape::Outline;
    c.region = {
        {lo, {lo.x + size, lo.y}, lo + glm::dvec2(size), {lo.x, lo.y + size}}};
    c.shaped.points = c.region.front();
    return c;
  };
  // Standing at 0, samples at 0 and 20 (10 apart from the next square's
  // end): the union is the 30 x 10 strip, the gap between them swept.
  const opening::United u = opening::Unite(
      {{square({0, 0}, 10)}, {square({0, 0}, 10)}, {square({20, 0}, 10)}});
  REQUIRE(u.crossings.size() == 1);
  CHECK_THAT(Area(u.crossings[0].shaped.points), WithinRel(300.0, 1e-6));
  CHECK(u.from[0].size() == 3);
  // Without the sweep two separate squares: a coarse study would leave
  // the web between them in the swing's way.
  const opening::United still =
      opening::Unite({{square({0, 0}, 10)}, {square({0, 0}, 10)}});
  REQUIRE(still.crossings.size() == 1);
  CHECK(still.crossings[0].shaped.points.size() == 4); // as it was
  CHECK_THAT(Area(still.crossings[0].shaped.points), WithinRel(100.0, 1e-9));
}

namespace {

// A 300 mm bar of 10 x 10 on a revolute at (0, 100, -5), swinging about Z
// through the Rig's plate at x = 150..153, and a study turning it from
// -10 to +10 degrees in `samples` steps.
struct Swing {
  uint64_t link = 0, study = 0;
};
Swing AddSwing(Rig& r, int samples) {
  Swing s;
  const uint64_t hinge = PlaceBox(r, "Hinge", {0, 100, -5}, {4, 4, 4});
  s.link = PlaceBox(r, "Link", {0, 100, -5}, {300, 10, 10});
  r.state.assembly->FindById(s.link)->fixed = false;
  Mate m;
  m.name = "pivot";
  m.type = MateType::Revolute;
  m.a.occurrenceId = hinge;
  m.a.anchor.origin = true;
  m.b.occurrenceId = s.link;
  m.b.anchor.origin = true;
  m.flipped = false;
  const uint64_t mate = r.state.assembly->AddMate(m);
  ui::SolveActiveAssembly(r.state);
  MotionStudy st;
  st.name = "Swing";
  st.driverMate = mate;
  st.driverDof = MateDof::Rotation;
  st.from = -10.0 * M_PI / 180.0;
  st.to = 10.0 * M_PI / 180.0;
  st.samples = samples;
  s.study = r.state.assembly->AddMotionStudy(st);
  return s;
}

// The loop's extent along the world's Y and Z, the plate placed at
// (150, -100, -100) unturned.
std::pair<double, double> SpanYZ(const opening::Cut& c,
                                 const opening::Loop& l) {
  glm::dvec2 lo(1e9), hi(-1e9);
  for (const glm::dvec2& q : opening::LoopPath(l)) {
    const glm::dvec3 p = c.plane.From(q);
    lo = glm::min(lo, glm::dvec2(p.y, p.z));
    hi = glm::max(hi, glm::dvec2(p.y, p.z));
  }
  return {hi.x - lo.x, hi.y - lo.y};
}

} // namespace

TEST_CASE("A link swinging through a panel leaves the union of its "
          "sections, and its gap holds at every sample",
          "[opening][motion]") {
  Rig r;
  const Swing sw = AddSwing(r, 9);
  Opening o = PartThrough(r, {sw.link}, 1.0);
  // Standing (at 0 degrees): its own section, 10 x 10 grown by 1.
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, o, &why);
  INFO(why);
  REQUIRE(id != 0);
  REQUIRE(r.Feature() != nullptr);
  {
    const opening::Cut& c = r.Feature()->cuts.at(0);
    const auto [y, z] = SpanYZ(c, c.loops.at(0));
    CHECK_THAT(y, WithinAbs(12.0, 0.05));
    CHECK_THAT(z, WithinAbs(12.0, 0.05));
  }
  // Over the swing: from the far face at -10 degrees (100 + 153 tan -10)
  // to the far face at +10 plus the bar's slanted width (100 + 153 tan 10 +
  // 10 / cos 10), grown by 1 either side; Z as it was.
  o.study = sw.study;
  REQUIRE(ui::SetOpening(r.state, id, o, &why));
  const Opening& got = *r.state.assembly->FindOpeningById(id);
  INFO(got.error);
  REQUIRE(got.error.empty());
  const opening::Cut& c = r.Feature()->cuts.at(0);
  REQUIRE(c.loops.size() == 1);
  const double t = std::tan(10.0 * M_PI / 180.0);
  const double want = 2.0 * 153.0 * t + 10.0 / std::cos(10.0 * M_PI / 180.0);
  const auto [y, z] = SpanYZ(c, c.loops[0]);
  CHECK_THAT(y, WithinAbs(want + 2.0, 0.1));
  CHECK_THAT(z, WithinAbs(12.0, 0.05));
  REQUIRE(got.report != nullptr);
  CHECK(got.report->poses == 10);
  REQUIRE(got.report->crossings.size() == 1);
  REQUIRE(got.report->gapMm.at(0).has_value());
  // The least over every pose: the clearance, at an end of the swing.
  CHECK_THAT(*got.report->gapMm[0], WithinAbs(1.0, 0.1));
  CHECK(got.report->gapSample.at(0) >= 0);
  // A coarse study (3 samples, 10 degrees apart) opens the same: each
  // sample's section is swept to the next.
  Rig r2;
  const Swing coarse = AddSwing(r2, 3);
  Opening o2 = PartThrough(r2, {coarse.link}, 1.0);
  o2.study = coarse.study;
  REQUIRE(ui::AddOpening(r2.state, o2, &why) != 0);
  const opening::Cut& c2 = r2.Feature()->cuts.at(0);
  CHECK_THAT(SpanYZ(c2, c2.loops.at(0)).first, WithinAbs(want + 2.0, 0.1));
}

TEST_CASE("An opening over a study that is gone errors and keeps its cut",
          "[opening][motion]") {
  Rig r;
  const Swing sw = AddSwing(r, 5);
  Opening o = PartThrough(r, {sw.link}, 1.0);
  o.study = sw.study;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, o, &why);
  REQUIRE(id != 0);
  const auto cuts = r.Feature()->cuts;
  REQUIRE(r.state.assembly->RemoveMotionStudy(sw.study));
  ui::SolveActiveAssembly(r.state);
  const Opening& got = *r.state.assembly->FindOpeningById(id);
  CHECK_THAT(got.error, ContainsSubstring("motion study"));
  CHECK(opening::SameCuts(r.Feature()->cuts, cuts));
}

// --- the grommet (docs/assemblies/routing.md#allowance-and-the-grommet) ---

namespace {

// A grommet part: a ring-ish block round a Frame at its origin whose route
// block states the bore and the panel hole, placed free in the Rig.
uint64_t PlaceGrommet(Rig& r, double bore, double hole) {
  const size_t active = static_cast<size_t>(r.state.activePart);
  ui::AddPart(r.state, "Grommet");
  r.state.document->AddFeature(std::make_unique<BoxFeature>(
      "Ring", glm::dvec3(-2.0, -15.0, -15.0), 4.0, 30.0, 30.0));
  auto f = std::make_unique<FrameFeature>("Seat", FrameKind::Explicit);
  f->zAxis = {0, 0, 1};
  f->xAxis = {1, 0, 0};
  FrameRoute fr;
  fr.boreMm = ExprValue{bore};
  fr.panelHoleMm = ExprValue{hole};
  f->route = fr;
  r.state.document->AddFeature(std::move(f));
  const uint64_t slot =
      r.state.parts.at(static_cast<size_t>(r.state.activePart)).id;
  ui::SetActivePart(r.state, active);
  Occurrence o;
  o.name = "Grommet";
  o.partId = slot;
  o.position = {0, 300, 0};
  const uint64_t id = r.state.assembly->AddOccurrence(o);
  ui::SolveActiveAssembly(r.state);
  return id;
}

Opening Grommeted(const Rig& r, uint64_t grommet) {
  Opening o = r.Through(0.0);
  o.clearanceMm.reset();
  o.allowance = OpeningAllowance{OpeningAllowanceKind::Grommet, grommet, {}};
  return o;
}

// Where the grommet's seat frame stands in the assembly: origin and Z.
std::pair<glm::dvec3, glm::dvec3> SeatOf(Rig& r, uint64_t grommet) {
  const Occurrence* occ = r.state.assembly->FindById(grommet);
  const Document* doc = ui::PartDocById(r.state, occ->partId);
  const FrameFeature* fr = nullptr;
  for (const auto& f : doc->GetFeatures())
    if (auto* x = dynamic_cast<const FrameFeature*>(f.get()))
      fr = x;
  const glm::dmat4 w = occ->Rigid() * fr->Matrix();
  return {glm::dvec3(w[3]), glm::normalize(glm::dvec3(w[2]))};
}

} // namespace

TEST_CASE("A grommet makes the hole its panel_hole_mm, is seated at the "
          "crossing and rides to it when the hose moves; the route's fit "
          "row reads its bore",
          "[opening][route]") {
  Rig r;
  const uint64_t g = PlaceGrommet(r, 12.0, 20.0);
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, Grommeted(r, g), &why);
  INFO(why);
  REQUIRE(id != 0);
  const OpeningFeature* f = r.Feature();
  REQUIRE(f != nullptr);
  const opening::Loop& l = f->cuts.at(0).loops.at(0);
  REQUIRE(l.circle);
  CHECK_THAT(l.radius, WithinAbs(10.0, 1e-9));
  // Seated on the face the run enters (x = 150), its Z out of the panel
  // there, on the run's axis.
  auto [at, z] = SeatOf(r, g);
  CHECK_THAT(at.x, WithinAbs(150.0, 1e-6));
  CHECK_THAT(at.y, WithinAbs(0.0, 1e-6));
  CHECK_THAT(at.z, WithinAbs(0.0, 1e-6));
  CHECK_THAT(z.x, WithinAbs(-1.0, 1e-9));
  CHECK(r.state.assembly->FindById(g)->attachedTo == r.occPlate);
  // The fit row: the 10 mm run through the 12 mm bore.
  const Route& line = *r.state.assembly->FindRouteById(r.route);
  auto fits = ui::OpeningFitChecks(*r.state.assembly, line);
  REQUIRE(fits.size() == 1);
  CHECK(fits[0].name == "fit");
  CHECK(fits[0].status == "pass");
  CHECK_THAT(fits[0].value, WithinAbs(10.0, 1e-9));
  CHECK_THAT(fits[0].limit, WithinAbs(12.0, 1e-9));
  const Opening& o = *r.state.assembly->FindOpeningById(id);
  REQUIRE((o.report && o.report->grommet));
  CHECK_THAT(o.report->grommet->holeMm, WithinAbs(20.0, 1e-9));

  // The hose moves: the block it ends at moves 40 up, the run crosses
  // higher, and the hole and the grommet follow it.
  r.state.assembly->FindById(r.occBlock)->position = {300, 40, 0};
  ui::SolveActiveAssembly(r.state);
  const Opening& moved = *r.state.assembly->FindOpeningById(id);
  INFO(moved.error);
  REQUIRE(moved.error.empty());
  REQUIRE(moved.report->crossings.size() == 1);
  const glm::dvec3 cross = glm::dvec3(
      moved.report->world * glm::dvec4(moved.report->crossings[0].at, 1.0));
  CHECK(cross.y > 5.0);
  std::tie(at, z) = SeatOf(r, g);
  CHECK_THAT(at.x, WithinAbs(150.0, 1e-6));
  CHECK_THAT(at.y, WithinAbs(cross.y, 1.0));
  const opening::Loop& l2 = r.Feature()->cuts.at(0).loops.at(0);
  CHECK_THAT(l2.radius, WithinAbs(10.0, 1e-9));
}

TEST_CASE("A grommet seated back where the project saved it is written as "
          "saved, bit for bit",
          "[opening][route]") {
  Rig r;
  const uint64_t g = PlaceGrommet(r, 12.0, 20.0);
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, Grommeted(r, g), &why);
  INFO(why);
  REQUIRE(id != 0);
  Occurrence* gr = r.state.assembly->FindById(g);
  const glm::dvec3 savedPos = gr->position;
  const glm::dquat savedRot = gr->orientation;
  r.state.assembly->SettlePoses();
  // The hose away and back: the grommet rides up with it and returns to a
  // seat a few ULP off the saved one, which it takes exactly.
  r.state.assembly->FindById(r.occBlock)->position = {300, 40, 0};
  ui::SolveActiveAssembly(r.state);
  CHECK(r.state.assembly->FindById(g)->position != savedPos);
  r.state.assembly->FindById(r.occBlock)->position = {300, 0, 0};
  ui::SolveActiveAssembly(r.state);
  gr = r.state.assembly->FindById(g);
  CHECK(gr->position == savedPos);
  CHECK(gr->orientation == savedRot);
}

TEST_CASE("A grommet too small for the run fails its fit; one with a "
          "clearance, a shape or a study is refused",
          "[opening][route]") {
  Rig r;
  const uint64_t g = PlaceGrommet(r, 8.0, 20.0);
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, Grommeted(r, g), &why);
  REQUIRE(id != 0);
  auto fits = ui::OpeningFitChecks(*r.state.assembly,
                                   *r.state.assembly->FindRouteById(r.route));
  REQUIRE(fits.size() == 1);
  CHECK(fits[0].status == "fail");

  Opening clear = Grommeted(r, g);
  clear.clearanceMm = 1.0;
  CHECK_THAT(ui::OpeningRefusal(r.state, clear),
             ContainsSubstring("clearance_mm is not read"));
  Opening rect = Grommeted(r, g);
  rect.shape = OpeningShape::Rect;
  CHECK_THAT(ui::OpeningRefusal(r.state, rect), ContainsSubstring("round"));
  Opening panel = Grommeted(r, g);
  panel.allowance->part = r.occPlate;
  CHECK_THAT(ui::OpeningRefusal(r.state, panel),
             ContainsSubstring("is its panel"));
  // A run wider than the panel hole.
  Rig r2;
  const uint64_t tight = PlaceGrommet(r2, 6.0, 8.0);
  CHECK_THAT(ui::OpeningRefusal(r2.state, Grommeted(r2, tight)),
             ContainsSubstring("wider than grommet"));
}

TEST_CASE("An edge trim adds its mm to the clearance", "[opening]") {
  Rig r;
  Opening o = r.Through(1.0);
  o.allowance = OpeningAllowance{OpeningAllowanceKind::EdgeTrim, 0, 2.0};
  std::string why;
  REQUIRE(ui::AddOpening(r.state, o, &why) != 0);
  const opening::Loop& l = r.Feature()->cuts.at(0).loops.at(0);
  REQUIRE(l.circle);
  CHECK_THAT(l.radius, WithinAbs(5.0 + 1.0 + 2.0, 1e-9));
}

TEST_CASE("A bad allowance is refused by the loader and the rule both, "
          "naming what is accepted",
          "[opening]") {
  struct Bad {
    nlohmann::json allowance;
    const char* says;
  };
  const std::vector<Bad> table = {
      {{{"for", "gromet"}, {"mm", 1.0}}, "'grommet' or 'edge_trim'"},
      {{{"for", "grommet"}}, "one of them"},
      {{{"for", "grommet"}, {"part", 5}, {"mm", 1.0}}, "one of them"},
      {{{"for", "edge_trim"}, {"part", 5}}, "a grommet's"},
      {{{"for", "edge_trim"}, {"mm", -1.0}}, "0 or more"},
      {{{"for", "grommet"}, {"mm", 1.0}, {"lip", 2}}, "lip"},
  };
  Opening base;
  base.id = 7;
  base.panelOccurrence = 1;
  base.through = {OpeningThrough{2, std::nullopt, 0, {}}};
  for (const Bad& b : table) {
    nlohmann::json j = DocumentIO::OpeningToJson(base);
    j["allowance"] = b.allowance;
    INFO(j.dump());
    CHECK_THROWS_WITH(DocumentIO::OpeningFromJson(j),
                      ContainsSubstring(b.says));
    // The same rule the RPC applies, where the loader got that far.
    const auto kind =
        opening::AllowanceFromName(b.allowance.value("for", std::string{}));
    if (kind && !b.allowance.contains("lip")) {
      OpeningAllowance a;
      a.kind = *kind;
      a.part = b.allowance.value("part", uint64_t{0});
      if (b.allowance.contains("mm"))
        a.mm = b.allowance.at("mm").get<double>();
      CHECK_THAT(opening::AllowanceProblem(a), ContainsSubstring(b.says));
    }
  }
}

TEST_CASE("An opening's edit is solved off the frame and lands as it is "
          "made in place; its undo and redo solve nothing",
          "[opening][route]") {
  // docs/assemblies/routing.md#route-edits-off-the-frame: set_opening's
  // handler run as a trial that changes nothing, its opening solved on the
  // route_edit job, then the handler again, solving nothing on the frame.
  using nlohmann::json;
  const auto call = [](Rig& r, const std::string& m, const json& p) {
    const auto out = remote::HandleRoutingRpc(r.state, m, remote::RpcParams(p));
    REQUIRE(out);
    return *out;
  };
  const bool part = GENERATE(false, true);
  INFO((part ? "a part through it" : "a route through it"));
  const auto rig = [&] {
    auto r = std::make_unique<Rig>();
    Opening o = r->Through(1.0);
    if (part)
      o = PartThrough(*r, {PlaceBox(*r, "Bar", {140, -10, 0}, {30, 30, 30})},
                      1.0);
    std::string why;
    const uint64_t id = ui::AddOpening(r->state, o, &why);
    INFO(why);
    REQUIRE(id != 0);
    return std::make_pair(std::move(r), id);
  };
  ui::ForgetOpeningSolves();
  auto [inPlace, id0] = rig();
  const json params = {{"opening", id0}, {"clearance_mm", 2.0}};
  const json here = call(*inPlace, "set_opening", params);

  ui::ForgetOpeningSolves();
  auto [rp, id] = rig();
  Rig& r = *rp;
  REQUIRE(id == id0);
  const remote::RpcParams p(params);
  const size_t undo = r.state.assemblyHistory.undo.size();
  const std::vector<opening::Cut> before = r.Feature()->cuts;
  const json listed = call(r, "list_openings", json::object());
  const auto untouched = [&] {
    return r.state.assemblyHistory.undo.size() == undo &&
           opening::SameCuts(r.Feature()->cuts, before) &&
           call(r, "list_openings", json::object()) == listed;
  };
  // (what the rig solved is kept: the undo below finds it)
  auto wait = remote::ParkRoutingRequest(r.state, "set_opening", p);
  REQUIRE(wait);
  REQUIRE(ui::BackgroundJobRunning(r.state, "route_edit"));
  CHECK(untouched()); // the trial put everything back
  ui::JoinBackgroundJobs(r.state, "route_edit");
  json got;
  REQUIRE(wait->Poll(r.state, p, got) == remote::Parking::Next::Dispatch);
  size_t work = ui::OpeningWorkOnThisThread();
  const json landed = call(r, "set_opening", params);
  CHECK(landed == here);
  // its gaps are measured on the panel as built, here; nothing is solved
  CHECK(ui::OpeningWorkOnThisThread() == work + 1);
  CHECK(r.state.assemblyHistory.undo.size() == undo + 1);
  const std::vector<opening::Cut> after = r.Feature()->cuts;

  // an undo and a redo find their solves and gaps: nothing is solved again
  work = ui::OpeningWorkOnThisThread();
  REQUIRE(ui::UndoAssembly(r.state));
  CHECK(opening::SameCuts(r.Feature()->cuts, before));
  CHECK(call(r, "list_openings", json::object()) == listed);
  REQUIRE(ui::RedoAssembly(r.state));
  CHECK(opening::SameCuts(r.Feature()->cuts, after));
  CHECK(ui::OpeningWorkOnThisThread() == work);

  // cancelled, or overtaken by an edit: refused, nothing changed
  for (const bool cancel : {true, false}) {
    INFO((cancel ? "cancelled" : "overtaken"));
    ui::ForgetOpeningSolves();
    auto [r2p, id2] = rig();
    Rig& r2 = *r2p;
    const size_t undo2 = r2.state.assemblyHistory.undo.size();
    const json listed2 = call(r2, "list_openings", json::object());
    wait = remote::ParkRoutingRequest(r2.state, "set_opening", p);
    REQUIRE(wait);
    if (cancel)
      CHECK(ui::CancelBackgroundJobs(r2.state, "route_edit") == 1);
    else
      r2.state.assembly->BumpVersion();
    ui::JoinBackgroundJobs(r2.state, "route_edit");
    if (cancel) {
      CHECK_THROWS_WITH(wait->Poll(r2.state, p, got),
                        ContainsSubstring("was cancelled"));
    } else {
      REQUIRE(wait->Poll(r2.state, p, got) == remote::Parking::Next::Dispatch);
      CHECK_THROWS_WITH(call(r2, "set_opening", params),
                        ContainsSubstring("the document changed while"));
    }
    CHECK(r2.state.assemblyHistory.undo.size() == undo2);
    CHECK(call(r2, "list_openings", json::object()) == listed2);
  }
}

TEST_CASE("An opening that does not solve is not solved again while nothing "
          "it reads moves",
          "[opening][route]") {
  Rig r;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  r.state.assembly->FindById(r.occPlate)->position.z = 50.0 + 1.0;
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  REQUIRE_THAT(r.state.assembly->FindOpeningById(id)->error,
               ContainsSubstring("does not cross"));
  const size_t work = ui::OpeningWorkOnThisThread();
  // a sync that moved nothing it reads: every edit's, every undo's
  r.state.assembly->BumpVersion();
  ui::SolveActiveAssembly(r.state);
  CHECK(ui::OpeningWorkOnThisThread() == work);
  CHECK_THAT(r.state.assembly->FindOpeningById(id)->error,
             ContainsSubstring("does not cross"));
}

TEST_CASE("An opening in error since its project opened keeps its panel's "
          "cut through the next syncs",
          "[opening][route]") {
  // As an open leaves it: the feature holds the saved cut, the opening no
  // report. The second sync took the cut out (an errored solve's report has
  // no crossings), and on the FS car rebuilt the undertray on the frame.
  Rig r;
  std::string why;
  const uint64_t id = ui::AddOpening(r.state, r.Through(2.0), &why);
  REQUIRE(id != 0);
  REQUIRE(r.Feature() != nullptr);
  const std::vector<opening::Cut> cuts = r.Feature()->cuts;
  r.state.assembly->FindById(r.occPlate)->position.z = 50.0 + 1.0;
  Opening& o = *r.state.assembly->FindOpeningById(id);
  o.report = nullptr;
  o.solvedKey = 0;
  for (int sync = 0; sync < 3; sync++) {
    INFO("sync " << sync);
    r.state.assembly->BumpVersion();
    ui::SolveActiveAssembly(r.state);
    CHECK_THAT(r.state.assembly->FindOpeningById(id)->error,
               ContainsSubstring("does not cross"));
    REQUIRE(r.Feature() != nullptr);
    CHECK(opening::SameCuts(r.Feature()->cuts, cuts));
  }
}

TEST_CASE("The bodies before an Opening feature are rebuilt from the "
          "history before it alone",
          "[opening]") {
  // A part an open installed from saved geometry has no regeneration cache
  // to read them from: its history up to the feature is rebuilt on a copy.
  // The copy rebuilt its whole history first -- the feature, everything
  // after it, on the FS car's undertray a heavy fillet inline -- and then
  // rolled back.
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("Plate", glm::dvec3(0.0),
                                              120.0 + 0.125, 80.0, 3.0));
  doc.AddFeature(std::make_unique<BoxFeature>("Tab", glm::dvec3(0, 0, 3.0),
                                              10.0, 10.0, 10.0));
  auto open = std::make_unique<OpeningFeature>("Openings");
  open->bodyId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::move(open));
  for (int k = 0; k < 3; k++) // after it
    doc.AddFeature(std::make_unique<BoxFeature>(
        "After " + std::to_string(k), glm::dvec3(200.0 + 20.0 * k, 0, 0), 5.0,
        5.0, 5.0));
  REQUIRE(doc.Regenerate());
  // as an open leaves it: the tip alone, nothing before the feature
  const std::unique_ptr<Document> baked = Document::CopyWithGeometry(doc);
  REQUIRE(baked->CachedBodiesAfter(1) == nullptr);
  const size_t rebuilds = BodiesBeforeRebuilds();
  const size_t executed = BodiesBeforeExecuted();
  const auto before = BodiesBefore(*baked, 2);
  REQUIRE(BodiesBeforeRebuilds() == rebuilds + 1);
  CHECK(BodiesBeforeExecuted() - executed == 2); // the two before it
  REQUIRE(before->size() == 2);
  const std::vector<Body>* inPlace = doc.CachedBodiesAfter(1);
  REQUIRE(inPlace != nullptr);
  for (size_t i = 0; i < 2; i++) {
    CHECK((*before)[i].createdBy == (*inPlace)[i].createdBy);
    CHECK_THAT((*before)[i].shape.Volume(),
               WithinRel((*inPlace)[i].shape.Volume(), 1e-12));
  }
}
