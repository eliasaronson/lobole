// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// DIN 3017-1 worm-drive hose clamps (docs/parts/README.md#hose-clamps): the
// vendored table, the clamp built from its row, and fit_hose_clamp's clamp
// on a hose's end -- on the run's axis, sized by the hose, counted in the
// BOM, judged by route_report.

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoseClampFeature.h"
#include "core/io/Serialization.h"
#include "core/parts/HoseClampTable.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/HoseClampActions.h"
#include "ui/RouteActions.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <numbers>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;

TEST_CASE("The hose clamp table is DIN 3017-1's", "[parts][hose_clamp]") {
  std::string why;
  const auto* rows = parts::HoseClamps(&why);
  INFO(why);
  REQUIRE(rows != nullptr);
  // Tabellen 3 and 4 (9 mm band) and 5 (13 mm), to 160 mm.
  CHECK(rows->size() == 37);
  const parts::HoseClampRow* r = parts::FindHoseClamp("20-32x9", &why);
  REQUIRE(r != nullptr);
  CHECK(r->dMin == 20);
  CHECK(r->dMax == 32);
  CHECK(r->b1 == 9);
  CHECK(r->s1Min == 0.5);
  CHECK(r->s1Max == 1.0);
  CHECK(r->b2 == 14);
  CHECK(r->h1 == 14);
  CHECK(r->adNm == 3);
  const parts::HoseClampRow* w = parts::FindHoseClamp("A 50-70x13", &why);
  REQUIRE(w != nullptr);
  CHECK(w->b1 == 13);
  CHECK(w->b2 == 20);
  CHECK(w->adNm == 5);
  CHECK(parts::HoseClampDesignation(*r) == "DIN 3017 A 20-32x9");
  for (const parts::HoseClampRow& x : *rows) {
    INFO(x.size);
    CHECK(x.dMin < x.dMax);
    CHECK(x.s1Min < x.s1Max);
  }
}

TEST_CASE("A hose clamp no row holds is refused naming the nearest",
          "[parts][hose_clamp]") {
  std::string why;
  CHECK(parts::FindHoseClamp("20-30x9", &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("20-32x9"));
  CHECK_THAT(why, ContainsSubstring("it carries"));
  // A hose is clamped by the range with the smallest upper end holding it,
  // of the narrowest band unless told.
  const parts::HoseClampRow* r = parts::HoseClampFor(20, std::nullopt, &why);
  REQUIRE(r != nullptr);
  CHECK(r->size == "12-22x9");
  r = parts::HoseClampFor(23, 13.0, &why);
  REQUIRE(r != nullptr);
  CHECK(r->size == "16-27x13");
  // Never interpolated, never the nearest substituted.
  CHECK(parts::HoseClampFor(6, std::nullopt, &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("8-12x9"));
  CHECK(parts::HoseClampFor(170, std::nullopt, &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("140-160x9"));
  CHECK(parts::HoseClampFor(20, 12.0, &why) == nullptr);
  CHECK_THAT(why, ContainsSubstring("9, 13"));
}

TEST_CASE("A hose clamp is built from its row and closed on its diameter",
          "[parts][hose_clamp]") {
  Document doc;
  doc.AddFeature(std::make_unique<HoseClampFeature>("Clamp", "20-32x9", 25.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& b = doc.GetBodies().front();
  CHECK(b.material == "steel");
  // The band's inside is the clamped diameter, named.
  bool inside = false;
  for (const auto& [i, n] : b.elementMap.names)
    inside = inside || n.ends_with("/bore");
  CHECK(inside);
  glm::dvec3 lo, hi;
  b.shape.GetBoundingBox(lo, hi, true);
  // Band 9 wide along Z; the housing envelope b2 = 14 wide.
  CHECK_THAT(hi.z - lo.z, WithinAbs(14.0, 1e-3));
  // h1 = 14 from the band's inside on +X; the band 1.0 thick (s1 max).
  CHECK_THAT(hi.x, WithinAbs(12.5 + 14.0, 1e-3));
  CHECK_THAT(lo.x, WithinAbs(-(12.5 + 1.0), 1e-3));
  // Outside its range: refused, naming the range.
  Document bad;
  bad.AddFeature(std::make_unique<HoseClampFeature>("Clamp", "20-32x9", 18.0));
  CHECK_FALSE(bad.Regenerate());
  CHECK_THAT(bad.GetFeature(0)->GetError(), ContainsSubstring("20 to 32"));
  // A size it does not carry: refused naming the nearest.
  Document unknown;
  unknown.AddFeature(
      std::make_unique<HoseClampFeature>("Clamp", "20-31x9", 25.0));
  CHECK_FALSE(unknown.Regenerate());
  CHECK_THAT(unknown.GetFeature(0)->GetError(), ContainsSubstring("20-32x9"));
  // It round-trips.
  const nlohmann::json j = DocumentIO::FeatureToJson(*doc.GetFeature(0));
  const auto back = DocumentIO::FeatureFromJson(j);
  const auto* c = dynamic_cast<const HoseClampFeature*>(back.get());
  REQUIRE(c != nullptr);
  CHECK(c->size == "20-32x9");
  CHECK(c->clampDMm.value == 25.0);
}

namespace {

void AddPort(Document& d, const std::string& name, glm::dvec3 origin,
             glm::dvec3 z) {
  auto f = std::make_unique<FrameFeature>(name, FrameKind::Explicit);
  for (int i = 0; i < 3; i++)
    f->origin[i] = origin[i];
  f->zAxis = z;
  f->xAxis = std::abs(z.z) < 0.9 ? glm::dvec3(0, 0, 1) : glm::dvec3(1, 0, 0);
  d.AddFeature(std::move(f));
}

RouteNode Stop(uint64_t id, uint64_t occ, const std::string& name) {
  RouteNode n;
  n.id = id;
  n.name = name;
  n.kind = RouteNodeKind::Stop;
  n.at.occurrenceId = occ;
  n.at.anchor.frameId = 1;
  return n;
}

// Two barbs facing each other, a 20 mm hose between them.
struct Rig {
  ui::AppState state;
  uint64_t occA = 0, occB = 0, route = 0;
};

void MakeRig(Rig& r) {
  r.state.document = std::make_unique<Document>();
  r.state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(r.state);
  r.state.parts.at(0).name = "Pump";
  AddPort(*r.state.document, "Outlet", {0, 0, 0}, {1, 0, 0});
  const uint64_t partA = r.state.parts.at(0).id;
  ui::AddPart(r.state, "Radiator");
  AddPort(*r.state.document, "Inlet", {0, 0, 0}, {-1, 0, 0});
  const uint64_t partB = r.state.parts.at(1).id;
  ui::SetActivePart(r.state, ui::AddAssembly(r.state, "Car"));
  AssemblyDocument& a = *r.state.assembly;
  Occurrence oa;
  oa.name = "Pump";
  oa.partId = partA;
  oa.fixed = true;
  r.occA = a.AddOccurrence(oa);
  Occurrence ob;
  ob.name = "Radiator";
  ob.partId = partB;
  ob.fixed = true;
  ob.position = {400, 100, 0};
  r.occB = a.AddOccurrence(ob);
  ui::SolveActiveAssembly(r.state);
  Route hose;
  hose.name = "Coolant";
  hose.kind = RouteKind::Hose;
  hose.section.odMm = 20.0;
  hose.section.wallMm = 3.5;
  hose.section.minBendRatio = 3.0;
  hose.nodes = {Stop(1, r.occA, "Outlet"), Stop(2, r.occB, "Inlet")};
  std::string why;
  r.route = ui::AddRoute(r.state, hose, &why);
  INFO(why);
  REQUIRE(r.route != 0);
}

std::vector<route::Check> Clamps(Rig& r) {
  return ui::HoseClampChecks(r.state, *r.state.assembly,
                             *r.state.assembly->FindRouteById(r.route));
}

} // namespace

TEST_CASE("A hose clamp fitted to a hose's end sits on its axis, sized by "
          "the hose",
          "[actions][parts][hose_clamp][route]") {
  Rig r;
  MakeRig(r);
  // Unclamped: route_report says so, without failing the hose.
  for (const route::Check& c : Clamps(r))
    CHECK(c.status == "unchecked");
  CHECK(Clamps(r).size() == 2);

  const size_t steps = r.state.assemblyHistory.undo.size();
  const size_t tabs = r.state.parts.size();
  const ui::HoseClampFit dry =
      ui::FitHoseClamp(r.state, r.route, 1, std::nullopt, true, "");
  INFO(dry.why);
  REQUIRE(dry.ok);
  CHECK(dry.occurrence == 0);
  CHECK(r.state.parts.size() == tabs);
  CHECK(r.state.assemblyHistory.undo.size() == steps);
  CHECK(dry.size == "12-22x9");

  const ui::HoseClampFit a =
      ui::FitHoseClamp(r.state, r.route, 1, std::nullopt, false, "");
  REQUIRE(a.ok);
  REQUIRE(a.occurrence != 0);
  CHECK(r.state.assemblyHistory.undo.size() == steps + 1);
  const ui::HoseClampFit b =
      ui::FitHoseClamp(r.state, r.route, 2, std::nullopt, false, "");
  REQUIRE(b.ok);
  CHECK(r.state.assemblyHistory.undo.size() == steps + 2);

  // Where its parts stand: the band's axis is the run's, its centre one
  // band width in from each barb.
  int found = 0;
  for (const assembly::FlatInstance& f : ui::FlattenActiveAssembly(r.state)) {
    const HoseClampFeature* c = SoleHoseClampOf(f.part);
    if (c == nullptr)
      continue;
    found++;
    CHECK(c->clampDMm.value == 20.0);
    const glm::dvec3 at(f.world[3]);
    const glm::dvec3 axis = glm::normalize(glm::dvec3(f.world[2]));
    if (f.rootOccurrenceId == a.occurrence) {
      CHECK_THAT(at.x, WithinAbs(9.0, 1e-9));
      CHECK_THAT(at.y, WithinAbs(0.0, 1e-9));
      CHECK_THAT(axis.x, WithinAbs(1.0, 1e-9));
    } else {
      CHECK_THAT(at.x, WithinAbs(391.0, 1e-9));
      CHECK_THAT(at.y, WithinAbs(100.0, 1e-9));
      CHECK_THAT(axis.x, WithinAbs(-1.0, 1e-9));
    }
    // The band's inside is ON the hose: radius 10 about that axis.
    CHECK(f.part->GetBodies().front().shape.Volume() > 0.0);
  }
  CHECK(found == 2);
  for (const route::Check& c : Clamps(r)) {
    INFO(c.note);
    CHECK(c.status == "pass");
  }

  // The BOM: one row, two of them, bought, its designation; weighed by
  // its geometry in steel (the standard states no mass).
  const ui::BomTable bom = ui::ComputeBom(r.state);
  bool row = false;
  for (const ui::BomRow& x : bom.rows) {
    if (x.standard != "din3017-1")
      continue;
    row = true;
    CHECK(x.designation == "A 12-22x9");
    CHECK(x.quantity == 2);
    CHECK(x.bought());
    CHECK(x.massKnown);
    CHECK(x.unitMassG > 1.0);
    CHECK(x.unitMassG < 20.0);
  }
  CHECK(row);

  // Refused, changing nothing: a second clamp on an end, a hose no range
  // holds.
  const size_t now = r.state.assemblyHistory.undo.size();
  const size_t occs = r.state.assembly->GetOccurrences().size();
  const ui::HoseClampFit twice =
      ui::FitHoseClamp(r.state, r.route, 1, std::nullopt, false, "");
  CHECK_FALSE(twice.ok);
  CHECK_THAT(twice.why, ContainsSubstring("already clamped"));
  const ui::HoseClampFit band =
      ui::FitHoseClamp(r.state, r.route, 1, 12.0, false, "");
  CHECK_FALSE(band.ok);
  CHECK_THAT(band.why, ContainsSubstring("9, 13"));
  const ui::HoseClampFit node =
      ui::FitHoseClamp(r.state, r.route, 7, std::nullopt, false, "");
  CHECK_FALSE(node.ok);
  CHECK_THAT(node.why, ContainsSubstring("not an end stop"));
  CHECK(r.state.assemblyHistory.undo.size() == now);
  CHECK(r.state.assembly->GetOccurrences().size() == occs);

  // The hose grows to 25 mm: both clamps no longer hold it, and say so.
  Route grown = *r.state.assembly->FindRouteById(r.route);
  grown.section.odMm = 25.0;
  std::string why;
  REQUIRE(ui::SetRoute(r.state, r.route, grown, &why));
  for (const route::Check& c : Clamps(r)) {
    INFO(c.note);
    CHECK(c.status == "fail");
    CHECK_THAT(c.note, ContainsSubstring("12 to 22"));
  }
}

TEST_CASE("Only a hose takes a worm-drive clamp", "[actions][hose_clamp]") {
  Rig r;
  MakeRig(r);
  Route line = *r.state.assembly->FindRouteById(r.route);
  line.kind = RouteKind::Cable;
  std::string why;
  REQUIRE(ui::SetRoute(r.state, r.route, line, &why));
  const ui::HoseClampFit f =
      ui::FitHoseClamp(r.state, r.route, 1, std::nullopt, false, "");
  CHECK_FALSE(f.ok);
  CHECK_THAT(f.why, ContainsSubstring("hose"));
  CHECK(Clamps(r).empty());
}
