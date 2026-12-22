// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The answers whose struct is filled from something built outside it -- a
// JSON builder in ui/ or core/, or a table -- throw std::logic_error when
// that source writes what the struct has no member for
// (remote/AnswerReadBack.h). Each is driven here over every branch of its
// source, iterating the source's own table where there is one, so a key or
// a row added without its member fails this test before a call fails for a
// user.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "TestPaths.h"
#include "bearing_fixtures.h"
#include "mesh_fixtures.h"
#include "mesh_organic.h"

#include "core/Attachment.h"
#include "core/Command.h"
#include "core/Feature.h"
#include "core/ImportAlign.h"
#include "core/MeasureRadius.h"
#include "core/MeshFit.h"
#include "core/PartMeasures.h"
#include "core/PrintAllowance.h"
#include "core/Requirements.h"
#include "core/SheetMetal.h"
#include "core/catalog/Catalog.h"
#include "core/features/BearingFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CamProfileFeature.h"
#include "core/features/ConvexHullFeature.h"
#include "core/features/CradleFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/ImportFeature.h"
#include "core/features/ShellFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/features/SweptVolumeFeature.h"
#include "core/features/WormFeature.h"
#include "core/fem/FemBeamStudy.h"
#include "core/fem/FemCheck.h"
#include "core/fem/SimDocument.h"
#include "core/io/RecognitionJson.h"
#include "core/io/Serialization.h"
#include "core/io/SerializeSimulation.h"
#include "core/io/Settings.h"
#include "core/tube/Rules.h"
#include "remote/AnswerReadBack.h"
#include "remote/FeatureReports.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteHelpers.h"
#include "remote/RequirementDetail.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/CatalogResults.h"
#include "remote/results/DispatchResults.h"
#include "remote/results/MeasureResults.h"
#include "remote/results/ModelingResults.h"
#include "remote/results/PrintResults.h"
#include "remote/results/SimulationResults.h"
#include "ui/AppState.h"
#include "ui/BearingActions.h"
#include "ui/DocumentSlots.h"
#include "ui/PrintJobActions.h"
#include "ui/RetainingRingActions.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>

using bearing_fixtures::BuildGroovedRod;
using bearing_fixtures::BuildRig;
using bearing_fixtures::GroovedRod;
using bearing_fixtures::Rig;
using nlohmann::json;

namespace {

// --- every key path a struct declares, and every one an answer carried ----

template <class T>
void StructPaths(const std::string& at, std::set<std::string>& out);

template <class M>
void MemberPaths(const std::string& at, std::set<std::string>& out) {
  using namespace remote::result;
  if constexpr (IsOptional<M>::value || IsNullable<M>::value)
    MemberPaths<typename M::value_type>(at, out);
  else if constexpr (IsVector<M>::value)
    MemberPaths<typename M::value_type>(at + "[]", out);
  else if constexpr (IsResult<M>::value)
    StructPaths<M>(at, out);
}

template <class T>
void StructPaths(const std::string& at, std::set<std::string>& out) {
  std::apply(
      [&](const auto&... f) {
        (
            [&] {
              using M =
                  std::decay_t<decltype(std::declval<const T&>().*(f.member))>;
              const std::string p = at.empty() ? std::string(f.name)
                                               : at + "." + std::string(f.name);
              out.insert(p);
              MemberPaths<M>(p, out);
            }(),
            ...);
      },
      LoboleResultFields(static_cast<const T*>(nullptr)));
}

template <class T> std::set<std::string> StructPaths(const std::string& at) {
  std::set<std::string> out;
  StructPaths<T>(at, out);
  return out;
}

void JsonPaths(const json& j, const std::string& at,
               std::set<std::string>& out) {
  if (j.is_object()) {
    for (auto it = j.begin(); it != j.end(); ++it) {
      const std::string p = at.empty() ? it.key() : at + "." + it.key();
      out.insert(p);
      JsonPaths(it.value(), p, out);
    }
  } else if (j.is_array()) {
    for (const json& e : j)
      JsonPaths(e, at + "[]", out);
  }
}

// What the struct declares and no answer reached: a branch of the builder
// these scenarios do not drive.
std::set<std::string> Unreached(const std::set<std::string>& declared,
                                const std::set<std::string>& reached) {
  std::set<std::string> out;
  for (const std::string& p : declared)
    if (!reached.count(p))
      out.insert(p);
  return out;
}

// --- check_seat and fit_bearing ---------------------------------------------

// check_seat's answer for one placed bearing, as the handler reads it back:
// it must not throw, and it must say exactly what ui::CheckSeat wrote.
struct SeatAnswers {
  std::set<std::string> seat;  // every path a check_seat answer carried
  std::set<std::string> other; // every path a fit_bearing other_ring carried

  void Seat(ui::AppState& state, uint64_t occurrence,
            const json* catalogEntry = nullptr) {
    const json report = ui::CheckSeat(state, occurrence, catalogEntry, "");
    INFO(report.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::SeatCheck(report));
    CHECK(answer == report);
    JsonPaths(answer, "", seat);
  }
  void Other(const ui::BearingFit& fit) {
    INFO(fit.otherRing.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::BearingOtherRing(fit.otherRing));
    CHECK(answer == fit.otherRing);
    JsonPaths(answer, "", other);
  }
};

const BearingFeature* BearingOf(ui::AppState& state, uint64_t occurrence) {
  const Occurrence* occ = state.assembly->FindById(occurrence);
  REQUIRE(occ != nullptr);
  const Document* part = ui::OccurrencePartDoc(state, *occ);
  REQUIRE(part != nullptr);
  for (const auto& f : part->GetFeatures())
    if (auto* b = dynamic_cast<const BearingFeature*>(f.get()))
      return b;
  FAIL("no bearing in occurrence " << occurrence);
  return nullptr;
}

// A housing plate in its own tab: a Ø`through` hole and, when `counterbore`
// is above zero, a Ø`counterbore` x 9 counterbore from z 11 -- the seat for
// a 6200's outer ring and the step it sits on. Returns the tab and the
// counterbore's (else the hole's) cylinder.
std::pair<size_t, ElementRef> AddHousing(ui::AppState& state,
                                         const std::string& name,
                                         double through, double counterbore,
                                         bool printed = false) {
  const int back = state.activePart;
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  if (printed)
    doc.SetPrintProcess(printfit::Process{"fdm", "petg"});
  doc.AddFeature(std::make_unique<BoxFeature>("Plate", glm::dvec3(-30, -30, 0),
                                              60.0, 60.0, 20.0));
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Through", glm::dvec3(0, 0, -1), glm::dvec3(0, 0, 1), through / 2.0,
      22.0));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Drill", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
      BooleanOp::Subtract));
  if (counterbore > 0.0) {
    const uint64_t drilled = doc.GetFeatures().back()->GetId();
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Counterbore", glm::dvec3(0, 0, 11), glm::dvec3(0, 0, 1),
        counterbore / 2.0, 10.0));
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Bore", drilled, doc.GetFeatures().back()->GetId(),
        BooleanOp::Subtract));
  }
  REQUIRE(doc.Regenerate());
  const double radius = (counterbore > 0.0 ? counterbore : through) / 2.0;
  const Body& body = doc.GetBodies().front();
  ElementRef seat;
  for (const auto& [index, mapped] : body.elementMap.names) {
    const auto face = Measure::DescribeFaceAt(body, index);
    if (face && face->kind == "cylinder" &&
        std::abs(face->radius - radius) < 1e-6)
      seat = ElementRef{body.createdBy, mapped};
  }
  REQUIRE(seat.IsSet());
  ui::SetActivePart(state, static_cast<size_t>(back));
  return {tab, seat};
}

uint64_t PlaceHousing(ui::AppState& state, size_t tab, double z) {
  Occurrence occ;
  occ.partId = state.parts[tab].id;
  occ.name = state.parts[tab].name;
  occ.position = glm::dvec3(0, 0, z);
  return state.assembly->AddOccurrence(occ);
}

} // namespace

TEST_CASE("check_seat and fit_bearing answer their structs on every branch",
          "[remote][contract][bearing]") {
  SeatAnswers seen;

  // A 6200 on a Ø10 journal against a Ø16 shoulder: SKF lists it (d_a, a
  // capped variant, r_a), so every check is the supplier's; then with an
  // installed catalog's limits; then off its shoulder. No housing: the
  // outer ring's checks are unverified, and fit_bearing's other ring has
  // nothing under it.
  {
    Rig rig;
    BuildRig(rig, 0.0, /*collarRadius=*/8.0);
    ui::BearingRequest place;
    place.designation = "6200";
    place.mateOther = true;
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    seen.Other(fit);
    seen.Seat(rig.state, fit.occurrence);
    catalog::Json options = {{"id", "demo"},     {"revision", "1"},
                             {"source", "test"}, {"license", "CC0-1.0"},
                             {"units", "mm"},    {"storage", "reference"}};
    const catalog::Json entry = catalog::Preview(
        "designation,bore_diameter,outer_diameter,width,shaft_min,shaft_max,"
        "shoulder_min,shoulder_max,fillet_radius_max\n"
        "6200,10,30,9,9.99,10.01,12,15,0.6\n",
        "csv", options);
    seen.Seat(rig.state, fit.occurrence, &entry);
    rig.state.assembly->FindById(fit.occurrence)->position.z += 1.0;
    seen.Seat(rig.state, fit.occurrence);
  }
  // The shoulder below d_a min, above d_a max, and a fillet past r_a max.
  for (const double collar : {6.5, 10.0}) {
    Rig rig;
    BuildRig(rig, 0.0, collar);
    ui::BearingRequest place;
    place.designation = "6200";
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    seen.Seat(rig.state, fit.occurrence);
  }
  {
    Rig rig;
    BuildRig(rig, /*fillet=*/1.0);
    ui::BearingRequest place;
    place.designation = "6200";
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    seen.Seat(rig.state, fit.occurrence);
  }
  // A designation SKF does not list (a 606): no abutment, the shoulder
  // judged against the ring's chamfer -- unverified when it reaches past it,
  // a pass with a catalog, a fail when it does not; an angular-contact row.
  for (const auto& [designation, collar, journal] :
       {std::tuple{"606", 5.0, 3.0}, std::tuple{"606", 3.2, 3.0},
        std::tuple{"7200 B", 8.0, 5.0}}) {
    INFO(designation << " on a Ø" << 2 * collar << " shoulder");
    Rig rig;
    BuildRig(rig, 0.0, collar, journal);
    ui::BearingRequest place;
    place.designation = designation;
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    seen.Seat(rig.state, fit.occurrence);
    catalog::Json options = {{"id", "demo"},     {"revision", "1"},
                             {"source", "test"}, {"license", "CC0-1.0"},
                             {"units", "mm"},    {"storage", "reference"}};
    const catalog::Json entry = catalog::Preview(
        "designation,bore_diameter,outer_diameter,width,shaft_min,shaft_max,"
        "shoulder_min,shoulder_max,fillet_radius_max\n" +
            std::string(designation) + ",6,17,6,5.99,6.01,7,9,0.3\n",
        "csv", options);
    seen.Seat(rig.state, fit.occurrence, &entry);
  }
  // Both rings: a housing bore around the journal is found on the axis
  // (fit_bearing's other ring, and check_seat's coaxial seat); once mated,
  // it is read through its mate; a bore of another size fails.
  {
    Rig rig;
    BuildRig(rig);
    const auto [tab, bore] = AddHousing(rig.state, "Housing", 30.0, 0.0);
    PlaceHousing(rig.state, tab, 5.0);
    ui::BearingRequest place;
    place.designation = "6200";
    ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    seen.Other(fit);
    seen.Seat(rig.state, fit.occurrence);
    auto* through =
        dynamic_cast<CylinderFeature*>(rig.state.parts[tab].doc->GetFeature(1));
    REQUIRE(through != nullptr);
    through->radius = 15.05;
    REQUIRE(rig.state.parts[tab].doc->Regenerate());
    seen.Seat(rig.state, fit.occurrence);
  }
  {
    Rig rig;
    BuildRig(rig);
    const auto [tab, bore] = AddHousing(rig.state, "Housing", 30.0, 0.0);
    PlaceHousing(rig.state, tab, 5.0);
    ui::BearingRequest place;
    place.designation = "6200";
    place.mateOther = true;
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    REQUIRE(fit.otherMate != 0);
    seen.Other(fit);
    seen.Seat(rig.state, fit.occurrence);
  }
  // In a housing by its outside: against a step inside D_a max, past it,
  // and a printed housing read at what it prints.
  for (const double step : {20.0, 27.0}) {
    ui::AppState state;
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
    const auto [tab, seat] = AddHousing(state, "Housing", step, 30.0);
    const uint64_t housing = PlaceHousing(state, tab, 0.0);
    ui::BearingRequest place;
    place.designation = "6200";
    const ui::BearingFit fit =
        ui::FitBearing(state, ui::RimPick{housing, seat}, place);
    REQUIRE(fit.ok);
    seen.Other(fit);
    seen.Seat(state, fit.occurrence);
  }
  {
    ui::AppState state;
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
    const double model =
        *printfit::ForBasic({"fdm", "petg"}, printfit::Printed::Hole, 30.0,
                            nullptr)
             .transform([](const printfit::Allowance& a) { return a.modelMm; });
    const auto [tab, seat] =
        AddHousing(state, "Printed housing", 20.0, model, /*printed=*/true);
    const uint64_t housing = PlaceHousing(state, tab, 0.0);
    ui::BearingRequest place;
    place.designation = "6200";
    const ui::BearingFit fit =
        ui::FitBearing(state, ui::RimPick{housing, seat}, place);
    INFO(fit.why);
    REQUIRE(fit.ok);
    seen.Seat(state, fit.occurrence);
  }
  // Mates that do not make a seat: the outside fastened to a journal, and a
  // mate whose other side names no face.
  {
    Rig rig;
    BuildRig(rig);
    ui::BearingRequest place;
    place.designation = "6200";
    const ui::BearingFit fit = ui::FitBearing(
        rig.state, ui::RimPick{rig.shaftOcc, rig.journal}, place);
    REQUIRE(fit.ok);
    const BearingFeature* bearing = BearingOf(rig.state, fit.occurrence);
    Mate wrong;
    wrong.type = MateType::Fastened;
    wrong.name = "Outside on a journal";
    wrong.a.occurrenceId = rig.shaftOcc;
    wrong.a.anchor.face = rig.journal;
    wrong.b.occurrenceId = fit.occurrence;
    wrong.b.anchor.face = {bearing->GetId(),
                           bearing->FaceName(BearingFeature::kOutside)};
    rig.state.assembly->AddMate(wrong);
    Mate faceless = wrong;
    faceless.name = "No face";
    faceless.a.anchor.face = {};
    faceless.b.anchor.face = {bearing->GetId(),
                              bearing->FaceName(BearingFeature::kBore)};
    rig.state.assembly->AddMate(faceless);
    seen.Seat(rig.state, fit.occurrence);
  }
  // Held by a retaining ring in its groove, no shoulder under it: a 6005
  // (SKF's, d_a printed) and a 7005 B (an angular-contact row, which SKF's
  // deep-groove table does not list) on a grooved rod.
  for (const char* designation : {"6005", "7005 B"}) {
    INFO(designation);
    GroovedRod rod;
    BuildGroovedRod(rod, 22.0);
    std::string error;
    const glm::dmat4 at =
        rod.world * glm::translate(glm::dmat4(1.0), glm::dvec3(0, 0, 10));
    const uint64_t bearing =
        ui::AddBearing(rod.state, designation, glm::dvec3(at[3]),
                       glm::normalize(glm::quat_cast(glm::dmat3(at))), &error);
    REQUIRE(bearing != 0);
    seen.Seat(rod.state, bearing); // the ring not fitted yet
    const ui::RetainingRingFit ring =
        ui::FitRetainingRing(rod.state, ui::RimPick{rod.occ, rod.floor}, false);
    REQUIRE(ring.ok);
    seen.Seat(rod.state, bearing);
  }

  // Every field of the two structs was carried by some answer above: each
  // is a branch of ui::CheckSeat or ui::FitBearing driven here. A field
  // listed here is not reached by a placed bearing, with why.
  std::set<std::string> seatDeclared = StructPaths<remote::SeatCheck>("");
  // The other ring's seat and diameter check are check_seat's own rows
  // (SeatRow, SeatCheckRow), whose every field the seat answers reached;
  // its own fields are the top level.
  std::set<std::string> otherDeclared;
  for (const std::string& p : StructPaths<remote::BearingOtherRing>(""))
    if (p.find('.') == std::string::npos)
      otherDeclared.insert(p);
  // fit_bearing's other ring is `{ring, error}` only when check_seat throws
  // on the bearing it has just placed, which no placed bearing does; the
  // decoder still carries it.
  otherDeclared.erase("error");
  CHECK_NOTHROW(remote::readback::BearingOtherRing(
      {{"ring", "outer"}, {"error", "a refusal"}}));
  CHECK(Unreached(seatDeclared, seen.seat) == std::set<std::string>{});
  CHECK(Unreached(otherDeclared, seen.other) == std::set<std::string>{});

  // And the decoder refuses what its struct lacks, rather than dropping it.
  CHECK_THROWS_AS(remote::readback::BearingOtherRing(
                      {{"ring", "outer"}, {"undeclared", 1}}),
                  std::logic_error);
}

// --- get_settings -----------------------------------------------------------

namespace {

// Every value a row may take that a request can set: its choices, its
// listed values (and, for a list row, each one alone), the ends of its
// range, both of a bool.
std::vector<json> ValuesOf(const settings::Field& f, const json& current) {
  std::vector<json> out{current};
  std::visit(
      [&](auto member) {
        using M = std::remove_cvref_t<decltype(settings::Settings{}.*member)>;
        if constexpr (std::is_same_v<M, bool>) {
          out.push_back(true);
          out.push_back(false);
        } else if constexpr (std::is_arithmetic_v<M>) {
          for (const float c : f.choices)
            out.push_back(static_cast<M>(c));
          if (f.choices.empty() && f.max > f.min) {
            out.push_back(static_cast<M>(f.min));
            out.push_back(static_cast<M>(f.max));
          }
        } else if constexpr (std::is_same_v<M, std::string>) {
          for (const char* v : f.values)
            out.push_back(v);
        } else {
          for (const char* v : f.values)
            out.push_back(json::array({v}));
        }
      },
      f.member);
  return out;
}

} // namespace

TEST_CASE("get_settings answers its struct for every row of the settings "
          "table, at every value",
          "[remote][contract][settings]") {
  ui::AppState state;
  state.gpuDevices = {"llvmpipe (LLVM)", "A discrete GPU"};
  const json defaults = settings::ToJson(state.settings);
  for (const settings::Field& f : settings::Fields()) {
    INFO("settings row " << f.key);
    // A row of the table is a member of the answer...
    CHECK(remote::result::HasField<remote::GetSettingsAnswer>(f.key));
    size_t set = 0;
    for (const json& value : ValuesOf(f, defaults.at(f.key))) {
      INFO("= " << value.dump());
      settings::Settings s = state.settings;
      std::string error;
      if (!settings::ApplyJson(s, json{{f.key, value}}, &error))
        continue; // a value this row refuses (a free list's combination)
      set++;
      ui::AppState at;
      at.settings = s;
      at.gpuDevices = state.gpuDevices;
      // ...and every value it takes is answered as the table writes it.
      json answer;
      REQUIRE_NOTHROW(answer = remote::readback::Settings(at));
      const json written = settings::ToJson(s);
      for (auto it = written.begin(); it != written.end(); ++it)
        CHECK(answer.at(it.key()) == it.value());
      CHECK(answer.at("devices") == json(state.gpuDevices));
      CHECK(answer.at("path") == settings::ConfigPath());
    }
    CHECK(set > 0);
  }
  // The keymap and the window, outside the table, at something other than
  // their defaults.
  ui::AppState at;
  at.settings.window = {10, 20, 800, 600, true};
  json answer;
  REQUIRE_NOTHROW(answer = remote::readback::Settings(at));
  CHECK(answer.at("window").at("maximized") == true);
}

// --- the tube and sheet-metal stocks ----------------------------------------

TEST_CASE("The tube and sheet-metal stocks answer every material of their "
          "tables",
          "[remote][contract][tube][sheet_metal]") {
  json tubes;
  REQUIRE_NOTHROW(tubes = remote::readback::TubeStock());
  for (const std::string& material : tube::Materials()) {
    INFO("tube material " << material);
    REQUIRE(tubes.contains(material));
    CHECK(tubes.at(material) == json(tube::SizesFor(material)));
  }
  CHECK(tubes.size() == tube::Materials().size());

  json sheets;
  REQUIRE_NOTHROW(sheets = remote::readback::SheetStock());
  std::map<std::string, json> want;
  for (const sheet::Gauge& g : sheet::GaugeTable())
    want[g.material].push_back(
        {{"gauge", g.designation}, {"thickness_mm", g.thickness}});
  for (const auto& [material, rows] : want) {
    INFO("sheet material " << material);
    REQUIRE(sheets.contains(material));
    CHECK(sheets.at(material) == rows);
  }
  CHECK(sheets.size() == want.size());
}

// --- check_attachment's counts by kind --------------------------------------

TEST_CASE("check_attachment counts every mate type and every hold kind",
          "[remote][contract][attachment]") {
  attach::Report rep;
  rep.paths = {"Frame", "Bracket", "Plate"};
  rep.roots = {1, 2, 3};
  rep.roles = {attach::Role::Part, attach::Role::Part, attach::Role::Part};
  rep.leaves = {0, 1, 2};
  rep.ground = {0};
  rep.floating = {{1}};
  rep.pieceLines = {"Bracket floats"};
  rep.checked = 2;
  attach::Has& has = rep.has[1];
  has.line = "Bracket: mated";
  for (const std::string& type : DocumentIO::MateTypeNames())
    has.mates[type] = 1;
  std::vector<std::string> holds = DocumentIO::JointKindNames();
  for (const char* kind : attach::kOtherHolds)
    holds.emplace_back(kind);
  for (const std::string& kind : holds)
    rep.edges.push_back({0, 2, kind, "by " + kind});

  json answer;
  REQUIRE_NOTHROW(answer = remote::AttachmentJson(rep));
  INFO(answer.dump(2));
  const json& mates = answer.at("floating").at(0).at("parts").at(0).at("mates");
  for (const std::string& type : DocumentIO::MateTypeNames()) {
    INFO("mate type " << type);
    CHECK(mates.value(type, 0) == 1);
  }
  for (const std::string& kind : holds) {
    INFO("hold " << kind);
    CHECK(answer.at("credited").value(kind, 0) == 1);
  }
}

// --- get_state's recognition and revision -----------------------------------

TEST_CASE("get_state's recognition and revision answer their structs",
          "[remote][contract][mesh_recognition]") {
  std::set<std::string> reached;
  const auto read = [&](const ImportFeature& imp) {
    const json rec = interchange::RecognitionJson(imp, false);
    INFO(rec.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::StateRecognition(rec));
    CHECK(answer == rec);
    JsonPaths(answer, "", reached);
  };
  const auto import = [](const std::filesystem::path& stl,
                         mesh::Representation rep) {
    auto imp = std::make_unique<ImportFeature>("download", stl.string());
    imp->keepOrigin = true;
    imp->upAxis = interchange::UpAxis::None;
    imp->representation = rep;
    return imp;
  };
  const fixtures::Part plate = fixtures::Plate();
  const auto stl = fixtures::WriteStl(plate, 0.0214, 0.26, "readback");
  for (const mesh::Representation rep :
       {mesh::Representation::Recognize, mesh::Representation::Facets,
        mesh::Representation::Mesh}) {
    Document doc;
    doc.AddFeature(import(stl, rep));
    const auto* imp = dynamic_cast<const ImportFeature*>(doc.GetFeature(0));
    REQUIRE(imp != nullptr);
    read(*imp);
  }
  // An open mesh: recognition cannot rebuild it, and says so (fell_back).
  const auto open = fixtures::WriteStl(plate, 0.05, 0.5, "readback-open");
  {
    std::string bytes;
    {
      std::ifstream in(open, std::ios::binary);
      bytes.assign(std::istreambuf_iterator<char>(in), {});
    }
    uint32_t count = 0;
    std::memcpy(&count, bytes.data() + 80, 4);
    count -= 1;
    std::memcpy(bytes.data() + 80, &count, 4);
    bytes.resize(bytes.size() - 50);
    std::ofstream out(open, std::ios::binary | std::ios::trunc);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  }
  {
    Document doc;
    doc.AddFeature(import(open, mesh::Representation::Recognize));
    const auto* imp = dynamic_cast<const ImportFeature*>(doc.GetFeature(0));
    REQUIRE(imp != nullptr);
    read(*imp);
  }
  std::filesystem::remove(stl);
  std::filesystem::remove(open);

  std::set<std::string> declared = StructPaths<remote::StateRecognition>("");
  // `demoted` counts regions a rebuild had to leave as facets, which a
  // fixture this size does not make; the decoder still carries it.
  declared.erase("bodies[].demoted");
  CHECK(Unreached(declared, reached) == std::set<std::string>{});
  CHECK_NOTHROW(
      remote::readback::StateRecognition({{"representation", "recognize"},
                                          {"min_sides", 12},
                                          {"bodies",
                                           {{{"body", "Body"},
                                             {"summary", "s"},
                                             {"triangles", 1},
                                             {"planes", 1},
                                             {"facets_left", 0},
                                             {"tolerance_mm", 0.01},
                                             {"demoted", 2},
                                             {"cylinders", 0},
                                             {"cones", 0},
                                             {"spheres", 0},
                                             {"tori", 0},
                                             {"polygonal", 0}}}}}));
  // A key the struct lacks is refused.
  CHECK_THROWS_AS(remote::readback::StateRecognition(
                      {{"representation", "mesh"}, {"undeclared", 1}}),
                  std::logic_error);

  Document part;
  json revision;
  REQUIRE_NOTHROW(revision = remote::readback::StateRevision(
                      remote::PartRevision(part, 7)));
  CHECK(revision.at("part_id") == 7);
}

// --- get_state's feature rows -----------------------------------------------

TEST_CASE("get_state's feature rows hold to their types' specs",
          "[remote][contract][serialization]") {
  // Every feature type of kFeatureTypes as the serializer writes it
  // (DocumentIO::FeatureToJson, get_state's row): every feature of every
  // part golden, read alone, and the types no golden holds, as each is made.
  // A key or a value its type's contract does not take throws, here before
  // in a get_state.
  std::set<std::string> seen;
  const auto check = [&](const Feature& f) {
    const json written = DocumentIO::FeatureToJson(f);
    INFO(written.dump());
    json row;
    CHECK_NOTHROW(row = remote::readback::StateFeatureParams(written));
    CHECK(row == written);
    seen.insert(f.TypeName());
  };
  size_t parts = 0;
  for (const auto& e : std::filesystem::directory_iterator(
           std::filesystem::path(TestSourceDir()) / "tests" / "golden")) {
    const std::string name = e.path().filename().string();
    if (!e.is_regular_file() || !name.ends_with(".json") ||
        name.ends_with(".expect.json"))
      continue;
    INFO(name);
    json j;
    {
      std::ifstream in(e.path());
      j = json::parse(in);
    }
    if (!j.is_object() || !j.contains("features") ||
        !j.at("features").is_array())
      continue;
    parts++;
    for (const json& fj : j.at("features")) {
      // One an older era wrote that only the document's migration reads
      // is skipped; a later golden holds its type.
      std::unique_ptr<Feature> f;
      try {
        f = DocumentIO::FeatureFromJson(fj);
      } catch (const std::exception&) {
        continue;
      }
      check(*f);
    }
  }
  REQUIRE(parts > 50);
  check(WormWheelFeature("Wheel", ElementRef{1, "1/face0"}));
  check(ShellFeature("Shell", 1, {ElementRef{1, "1/face0"}}, 1.0));
  check(DraftFeature("Draft", 1, {ElementRef{1, "1/face0"}}, 3.0));
  for (const DocumentIO::FeatureTypeInfo& info : DocumentIO::FeatureTypes()) {
    INFO("no golden holds a " << info.type << ": add one, or make one here");
    CHECK(seen.contains(info.type));
  }
  // A key its spec lacks, and a type no row names, are refused.
  json bogus = DocumentIO::FeatureToJson(
      WormWheelFeature("Wheel", ElementRef{1, "1/face0"}));
  bogus["undeclared"] = 1;
  CHECK_THROWS_AS(remote::readback::StateFeatureParams(bogus),
                  std::logic_error);
  CHECK_THROWS_AS(remote::readback::StateFeatureParams(
                      json{{"type", "Sprocket"}, {"name", "s"}}),
                  std::logic_error);
}

// --- an import's recognition, a catalog record, a print job ---------------

TEST_CASE("An import's recognition answers its struct with every list",
          "[remote][contract][mesh_recognition]") {
  std::set<std::string> reached;
  // One fixture per kind of surface the recogniser lists: holes
  // (cylinders), a countersink and prisms (cones, polygonal), a dome
  // (spheres, an axis off vertical), rounded corners (tori).
  for (const fixtures::Part& part :
       {fixtures::Plate(), fixtures::Bracket(), fixtures::ObliqueAndDome(),
        fixtures::RoundedCorners()}) {
    INFO(part.name);
    const auto stl = fixtures::WriteStl(part, 0.0214, 0.26, "readback-list");
    for (const mesh::Representation rep :
         {mesh::Representation::Recognize, mesh::Representation::Mesh}) {
      Document doc;
      auto imp = std::make_unique<ImportFeature>("download", stl.string());
      imp->keepOrigin = true;
      imp->upAxis = interchange::UpAxis::None;
      imp->representation = rep;
      doc.AddFeature(std::move(imp));
      const auto* f = dynamic_cast<const ImportFeature*>(doc.GetFeature(0));
      REQUIRE(f != nullptr);
      const json rec = interchange::RecognitionJson(*f, true);
      INFO(rec.dump(2));
      json answer;
      REQUIRE_NOTHROW(answer = remote::readback::ImportRecognition(rec));
      CHECK(answer == rec);
      JsonPaths(answer, "", reached);
    }
    std::filesystem::remove(stl);
  }
  std::set<std::string> declared =
      StructPaths<remote::ImportRecognitionRow>("");
  // `demoted` and `fell_back` are get_state's case too (the counts test
  // above reaches fell_back on an open mesh, demoted on none); a radius of
  // each kind is the kind's own key.
  declared.erase("bodies[].demoted");
  declared.erase("bodies[].fell_back");
  // One struct (RecognizedRound) holds every kind's round; each kind
  // writes its own of the optional keys, so the others are no branch.
  const std::map<std::string, std::set<std::string>> own = {
      {"cylinders", {"radius_mm", "axis"}},
      {"cones", {"half_angle_deg", "axis"}},
      {"spheres", {"radius_mm"}},
      {"tori", {"major_radius_mm", "minor_radius_mm", "axis"}}};
  for (const auto& [kind, keys] : own)
    for (const char* key : {"radius_mm", "major_radius_mm", "minor_radius_mm",
                            "axis", "half_angle_deg"})
      if (!keys.count(key))
        declared.erase("bodies[]." + kind + "[]." + key);
  CHECK(Unreached(declared, reached) == std::set<std::string>{});
  CHECK_THROWS_AS(remote::readback::ImportRecognition(
                      {{"representation", "mesh"}, {"undeclared", 1}}),
                  std::logic_error);
}

TEST_CASE("A catalog record answers its struct with every field",
          "[remote][contract][catalog]") {
  const json options = {
      {"id", "readback"},     {"revision", "1"}, {"source", "test fixture"},
      {"license", "CC0-1.0"}, {"units", "mm"},   {"storage", "embedded"}};
  // Every column catalog::Normalize knows, and one it does not.
  const json rows = json::array({{{"designation", "B-25"},
                                  {"bore_diameter", 25},
                                  {"outer_diameter", 52},
                                  {"width", 15},
                                  {"shaft_min", 24.99},
                                  {"shaft_max", 25.01},
                                  {"housing_min", 51.99},
                                  {"housing_max", 52.02},
                                  {"shoulder_min", 30},
                                  {"shoulder_max", 31},
                                  {"fillet_radius_max", 1},
                                  {"step_reference", "b25.step"},
                                  {"colour", "blue"}},
                                 {{"designation", "B-30"},
                                  {"bore_diameter", 30},
                                  {"outer_diameter", 62},
                                  {"width", 16}}});
  const json entry = catalog::Preview(rows.dump(), "json", options);
  std::set<std::string> reached;
  for (const json& r : entry.at("records")) {
    INFO(r.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::CatalogRecord(r));
    CHECK(answer == r);
    JsonPaths(answer, "", reached);
  }
  CHECK(Unreached(StructPaths<remote::CatalogRecord>(""), reached) ==
        std::set<std::string>{});
  json extra = entry.at("records")[0];
  extra["undeclared"] = 1;
  CHECK_THROWS_AS(remote::readback::CatalogRecord(extra), std::logic_error);
}

TEST_CASE("export_print_job's summary answers its struct on every branch",
          "[remote][contract][print]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  auto profile = printfit::ProfileFromBuiltin("Readback P1S", "fdm", "pla");
  REQUIRE(profile);
  profile->layerHeightMm = 0.2;
  profile->bedMm = std::array<double, 3>{256.0, 256.0, 250.0};
  const auto part = [&](const std::string& name, bool zones) {
    const size_t tab = ui::AddPart(state, name);
    ui::SetActivePart(state, tab);
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Block", glm::dvec3(60.0, 60.0, 0.0), 10.0, 10.0, 10.0));
    REQUIRE(state.document->Regenerate());
    printfit::Profile p = *profile;
    if (zones)
      p.bedExcludeMm = {{0.0, 0.0, 18.0, 28.0}};
    state.document->SetPrintProcess(printfit::FromProfile(p));
    if (zones) { // every print setting set, on the part
      printset::PartSettings ps;
      ps.part.walls = 3;
      ps.part.topLayers = 4;
      ps.part.bottomLayers = 4;
      ps.part.infillPct = 20.0;
      ps.part.infill = printset::Infill::Gyroid;
      ps.part.supports = false;
      ps.part.brim = printset::Brim::Outer;
      ps.part.direction = glm::dvec3(0.0, 0.0, 1.0);
      state.document->SetPrintSettings(ps);
    }
    return state.document.get();
  };
  Document* plain = part("plain", false);
  Document* zoned = part("zoned", true);
  // A project config with every key a project needs, its layer another
  // than the profile's (a note, not a refusal).
  const json config = {
      {"printer_settings_id", "Bambu Lab P1S 0.4 nozzle"},
      {"print_settings_id", "0.20mm Standard @BBL X1C"},
      {"filament_settings_id", {"Bambu PLA Basic @BBL P1S 0.4 nozzle"}},
      {"nozzle_diameter", {"0.4"}},
      {"printable_height", "250"},
      {"printable_area", {"0x0", "256x0", "256x256", "0x256"}},
      {"bed_exclude_area", {"0x0", "18x0", "18x28", "0x28"}},
      {"filament_type", {"PLA"}},
      {"layer_height", "0.3"}};
  std::set<std::string> reached;
  const auto read = [&](Document* doc, const std::optional<json>& cfg) {
    const auto built =
        ui::BuildPrintJob(state, {ui::JobPlateAsk{doc, "plate"}}, cfg, "job");
    INFO((built ? std::string() : built.error()));
    REQUIRE(built);
    INFO(built->summary.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::PrintJobSummary(built->summary,
                                                               "/tmp/job.3mf"));
    json expect = built->summary;
    expect["path"] = "/tmp/job.3mf";
    CHECK(answer == expect);
    JsonPaths(answer, "", reached);
  };
  read(plain, std::nullopt);
  // In place: json converts to an optional by itself too, and GCC 15 calls
  // the two ways ambiguous.
  read(zoned, std::optional<json>(std::in_place, config));
  std::set<std::string> declared = StructPaths<remote::PrintJobExport>("");
  // A mesh body's note and a Derived copy's source part: export_print_job
  // over a scan and a copy, which tests/print_job_smoke.py drives under the
  // strict server.
  for (const char* p :
       {"plates[].objects[].mesh_note", "plates[].objects[].source_part"})
    declared.erase(p);
  CHECK(Unreached(declared, reached) == std::set<std::string>{});
  CHECK_THROWS_AS(remote::readback::PrintJobSummary(
                      json{{"name", "j"}, {"undeclared", 1}}, "/tmp/x.3mf"),
                  std::logic_error);
}

// --- align_import's fit ---------------------------------------------------

TEST_CASE("align_import's fit answers its mode's struct on every branch",
          "[remote][contract][import][align][mesh_body]") {
  // Every mode of importalign::Mode, through the real fit (Align, BestFit),
  // over each branch its report has: a fit that writes a key its mode's
  // struct lacks throws, here before in a call.
  std::map<std::string, std::set<std::string>> reached;
  const auto read = [&](importalign::Mode mode, const json& report) {
    const std::string name = importalign::ToString(mode);
    INFO(name << ": " << report.dump());
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::AlignFit(name, report));
    CHECK(answer == report);
    JsonPaths(answer, "", reached[name]);
  };
  const auto importOf = [](const mesh::TriMesh& m, const std::string& tag,
                           Document& doc) {
    const auto stl = fixtures::WriteStl(m, tag);
    auto imp = std::make_unique<ImportFeature>("scan", stl.string());
    imp->upAxis = interchange::UpAxis::None;
    imp->representation = mesh::Representation::Mesh;
    doc.AddFeature(std::move(imp));
    std::filesystem::remove(stl);
    REQUIRE(doc.GetBodies().size() == 1);
    return dynamic_cast<ImportFeature*>(doc.GetFeature(0));
  };
  const auto align = [&](Document& doc, const ImportFeature& imp,
                         const importalign::Request& rq) {
    importalign::Result res;
    std::string why;
    REQUIRE(importalign::Align(importalign::ImportBodies(doc, imp),
                               imp.placement, rq, res, why));
    read(rq.mode, res.report);
  };
  const auto bestFit = [&](const importalign::BestFitInput& in,
                           const importalign::Request& rq) {
    importalign::Result res;
    std::string why;
    REQUIRE(importalign::BestFit(in, {}, rq, {}, res, why));
    REQUIRE_FALSE(res.cancelled);
    read(rq.mode, res.report);
  };
  const auto share = [](mesh::TriMesh m) {
    return std::make_shared<const mesh::TriMesh>(std::move(m));
  };

  const fixtures::Block block = fixtures::ScannedBlock(0.5, 0.0);
  Document blockDoc;
  const ImportFeature* blockImp =
      importOf(block.organic.mesh, "readback-align-block", blockDoc);
  for (int k = 0; k <= static_cast<int>(importalign::Mode::BestFit); ++k) {
    const auto mode = static_cast<importalign::Mode>(k);
    DYNAMIC_SECTION(importalign::ToString(mode)) {
      importalign::Request rq;
      rq.mode = mode;
      switch (mode) {
      case importalign::Mode::Floor: {
        // A grown region on the block's flat bottom...
        rq.pointsMm = {block.ToWorld({0.0, 0.0, -block.half.z})};
        align(blockDoc, *blockImp, rq);
        // ...and the rim of an open scan's hole.
        const fixtures::Organic cut = fixtures::CutFigurine(4000);
        Document doc;
        const ImportFeature* imp =
            importOf(cut.mesh, "readback-align-open", doc);
        const mesh::TriMesh& m = *doc.GetBodies()[0].mesh;
        uint32_t rim = mesh::kNone;
        for (uint32_t t = 0; t < m.triangles.size() && rim == mesh::kNone; t++)
          for (int e = 0; e < 3; e++)
            if (m.neighbour[t][e] == mesh::kNone)
              rim = t;
        REQUIRE(rim != mesh::kNone);
        rq.pointsMm = {
            (m.Corner(rim, 0) + m.Corner(rim, 1) + m.Corner(rim, 2)) / 3.0};
        align(doc, *imp, rq);
        break;
      }
      case importalign::Mode::ThreePoints:
        rq.pointsMm = {block.ToWorld({-8.0, -6.0, -block.half.z}),
                       block.ToWorld({8.0, -6.0, -block.half.z}),
                       block.ToWorld({0.0, 6.0, -block.half.z})};
        align(blockDoc, *blockImp, rq);
        break;
      case importalign::Mode::Principal: {
        // A block's three spreads differ; a sphere's are alike, and noted.
        align(blockDoc, *blockImp, rq);
        Document doc;
        const ImportFeature* imp = importOf(
            fixtures::NoisySphere(2000, 20.0).mesh, "readback-align-ball", doc);
        align(doc, *imp, rq);
        break;
      }
      case importalign::Mode::Scale:
        rq.pointsMm = {block.ToWorld({-10.0, 0.0, -block.half.z}),
                       block.ToWorld({10.0, 0.0, -block.half.z})};
        rq.distanceMm = 50.0;
        align(blockDoc, *blockImp, rq);
        break;
      case importalign::Mode::BestFit: {
        // A plate: the closest other attitude, on its back, well behind.
        const fixtures::Solid plate =
            fixtures::ScannedSolid(fixtures::SolidShape::Plate, 0.5, 0.03);
        importalign::BestFitInput in;
        in.scan = {share(plate.scan.mesh)};
        in.onto = {share(plate.body)};
        in.ontoName = "plate";
        // As a B-Rep's tessellation would say it.
        in.ontoChordMm = 0.01;
        bestFit(in, rq);
        // A block its own half turns lay on itself: ambiguous, and noted.
        const fixtures::Block scan = fixtures::ScannedBlock(0.5, 0.05);
        in.scan = {share(scan.organic.mesh)};
        in.onto = {share(block.organic.mesh)};
        in.ontoName = "block";
        in.ontoChordMm = 0.0;
        bestFit(in, rq);
        // Three pairs whose distances differ: a scale a best fit keeps.
        importalign::Request pairs = rq;
        for (const glm::dvec3& l : {glm::dvec3(-10.0, -8.0, block.half.z),
                                    glm::dvec3(10.0, -8.0, block.half.z),
                                    glm::dvec3(-10.0, 8.0, block.half.z)})
          pairs.pairsMm.push_back({block.ToWorld(1.1 * l), block.ToWorld(l)});
        bestFit(in, pairs);
        break;
      }
      default:
        FAIL("a mode this test does not drive: add it");
      }
    }
  }
  // Each mode's struct, reached by its mode's reports.
  const auto check = [&](importalign::Mode mode,
                         const std::set<std::string>& declared) {
    const std::string name = importalign::ToString(mode);
    if (reached.count(name)) {
      INFO(name);
      CHECK(Unreached(declared, reached[name]) == std::set<std::string>{});
    }
  };
  check(importalign::Mode::Floor, StructPaths<remote::AlignFitFloor>(""));
  check(importalign::Mode::ThreePoints,
        StructPaths<remote::AlignFitThreePoints>(""));
  check(importalign::Mode::Principal,
        StructPaths<remote::AlignFitPrincipal>(""));
  check(importalign::Mode::Scale, StructPaths<remote::AlignFitScale>(""));
  check(importalign::Mode::BestFit, StructPaths<remote::AlignFitBestFit>(""));
  CHECK_THROWS_AS(remote::readback::AlignFit("scale", json{{"measured_mm", 1.0},
                                                           {"factor", 2.0},
                                                           {"undeclared", 1}}),
                  std::logic_error);
}

// --- a feature's report ----------------------------------------------------

namespace {
// The paths of every alternative of a variant, each under its own name.
template <class V> struct ReportPaths;
template <class... R> struct ReportPaths<std::variant<R...>> {
  static std::set<std::string> Of(size_t index) {
    std::set<std::string> out;
    size_t k = 0;
    ((k++ == index ? (void)(out = StructPaths<R>("")) : (void)0), ...);
    return out;
  }
};
} // namespace

TEST_CASE("A feature's report answers its type's struct on every branch",
          "[remote][contract]") {
  // Every type of remote::ReportingFeatureTypes (the table FeatureReportOf
  // reads), its report filled over each branch of its ReportJson: a key the
  // feature writes that its struct lacks throws, here before in a call.
  const ElementRef face{1, "1/face0"};
  for (size_t index = 0; index < remote::ReportingFeatureTypes().size();
       ++index) {
    const std::string type(remote::ReportingFeatureTypes()[index]);
    INFO(type);
    std::set<std::string> reached;
    size_t reports = 0;
    const auto read = [&](const Feature& f) {
      REQUIRE(f.TypeName() == type);
      json answer;
      REQUIRE_NOTHROW(answer = remote::readback::FeatureReport(f));
      INFO(answer.dump());
      REQUIRE(answer.is_object());
      const auto rep = remote::FeatureReportOf(f);
      REQUIRE(rep);
      CHECK(rep->index() == index);
      JsonPaths(answer, "", reached);
      reports++;
    };
    for (const bool branch : {false, true}) {
      if (type == "Worm" || type == "WormWheel") {
        worm::PairSpec spec;
        spec.module = 1.5;
        spec.starts = 1;
        spec.teeth = 30;
        spec.wormPitchDia = 15.0;
        if (type == "Worm") {
          WormFeature w("Worm", face);
          w.report.valid = true;
          w.report.spec = spec;
          w.report.sizes = worm::Size(spec);
          w.report.length = 20.0;
          read(w);
        } else {
          WormWheelFeature w("Wheel", face);
          w.report.valid = true;
          w.report.spec = spec;
          w.report.sizes = worm::Size(spec);
          w.report.hob.tipRadius = w.report.sizes.wheelTipRadius;
          // Past 0.67 d1 the face is noted.
          w.report.faceWidth = branch ? 0.8 * spec.wormPitchDia : 6.0;
          w.report.replicated = branch;
          read(w);
        }
      } else if (type == "CamProfile") {
        CamProfileFeature c("Cam", face);
        c.report.valid = true;
        c.report.baseRadius = 20.0;
        c.report.width = 8.0;
        // A follower that turns reads in degrees; a flat one has a face.
        c.report.follower.motion = branch ? cammech::FollowerMotion::Turn
                                          : cammech::FollowerMotion::Slide;
        c.report.follower.kind = branch ? cammech::FollowerKind::Flat
                                        : cammech::FollowerKind::Roller;
        c.report.motion.segments = {{180.0, 5.0}, {360.0, -5.0}};
        c.report.profile.drops = {{90.0, 5.0, 0.0}};
        c.report.profile.minConcaveRadiusMm = branch ? 30.0 : 0.0;
        c.report.derived = {"base_radius"};
        read(c);
      } else if (type == "Cradle") {
        CradleFeature c("Cradle", 1, 2);
        c.report.built = true;
        c.report.clearanceMm = 0.3;
        c.report.clearanceFrom = "clearance_mm";
        c.report.coarsened = branch;
        c.report.toolDeflectionMm = branch ? 0.02 : 0.0;
        c.report.targetDeflectionMm = branch ? 0.03 : 0.0;
        read(c);
      } else if (type == "Boolean") {
        BooleanFeature b("Boolean", 1, 2, BooleanOp::Subtract);
        b.meshReport.mesh = true;
        b.meshReport.triangles = 1200;
        b.meshReport.targetDeflectionMm = branch ? 0.02 : 0.0;
        b.meshReport.toolDeflectionMm = branch ? 0.03 : 0.0;
        read(b);
      } else if (type == "ConvexHull") {
        ConvexHullFeature h("Hull", {1});
        h.report.built = true;
        h.report.deflectionMm = 0.05;
        h.report.summary = "1 body";
        read(h);
      } else if (type == "SnapHook") {
        SnapHookFeature h("Hook", face);
        h.report.valid = true;
        h.report.length = 12.0;
        h.report.undercut = 1.0;
        h.report.elastica.deflectionMm = branch ? 0.9 : 0.0;
        h.report.derived = {"thickness_mm"};
        // Printed: the limit it is held to and the forces; a catch that
        // locks has no removal force.
        if (branch) {
          h.report.flexPlane = "in_layer";
          h.report.limitPct = 4.0;
          h.report.limitFrom = "PLA";
          h.report.limitSource = "material";
          h.report.designFactor = 1.5;
          h.report.permissiblePct = 2.7;
          h.report.deflectionForceN = 3.0;
          h.report.insertionForceN = 5.0;
          h.report.removalForceN = 9.0;
          read(h);
          h.report.removalForceN.reset();
          read(h);
        } else {
          read(h);
        }
      } else if (type == "SweptVolume") {
        SweptVolumeFeature v("Swept");
        v.report.built = true;
        v.report.clearanceMm = 2.0;
        v.report.derivedResolution = branch;
        read(v);
      } else {
        FAIL("a reporting feature type this test does not fill: add it");
      }
    }
    CHECK(reports >= 2);
    CHECK(Unreached(ReportPaths<remote::FeatureReport>::Of(index), reached) ==
          std::set<std::string>{});
  }
  // A feature that reports nothing answers no report.
  CradleFeature unbuilt("Cradle", 1, 2);
  CHECK(remote::readback::FeatureReport(unbuilt).is_null());
}

// --- fit_primitive, min_radius ----------------------------------------------

TEST_CASE("fit_primitive answers its struct for every kind and branch",
          "[remote][contract][fit]") {
  std::set<std::string> reached;
  for (const mesh::Kind kind :
       {mesh::Kind::Plane, mesh::Kind::Cylinder, mesh::Kind::Cone,
        mesh::Kind::Sphere, mesh::Kind::Torus}) {
    for (const bool variant : {false, true}) {
      INFO(mesh::KindName(kind) << (variant ? " (the other branches)" : ""));
      meshfit::Result r;
      r.region.fit.ok = true;
      r.region.fit.kind = kind;
      r.region.fit.radius = 5.0;
      r.region.fit.minor = 1.0;
      r.region.fit.halfAngle = 0.3;
      r.region.triangles = {0, 1, 2};
      r.region.area = 12.0;
      r.region.used = 9;
      r.region.length = 20.0;
      r.region.extent = {10.0, 4.0};
      r.region.concave = variant;
      // A partial arc warns; a whole one does not.
      r.region.arc = variant ? 0.5 : 6.0;
      r.body = "Body";
      r.toleranceMm = 0.05;
      r.clipSigma = variant ? 0 : 2; // 0 is "all"
      r.seedsTried = variant ? 3 : 1;
      r.chosen = variant;
      if (variant)
        r.tried = {meshfit::Candidate{kind, true, 12.0, 0.01, "", false},
                   meshfit::Candidate{mesh::Kind::Torus, false, 0.0, 0.0,
                                      "no torus there", false}};
      json answer;
      REQUIRE_NOTHROW(answer = remote::readback::FitPrimitive(r, 42));
      // What a datum fitted to a body keeps, get_state's `fitted`.
      CHECK(remote::readback::DatumFit(meshfit::ResultJson(r)) ==
            meshfit::ResultJson(r));
      json expect = meshfit::ResultJson(r);
      expect["feature_id"] = 42;
      CHECK(answer == expect);
      JsonPaths(answer, "", reached);
    }
  }
  CHECK(Unreached(StructPaths<remote::FitPrimitiveRow>(""), reached) ==
        std::set<std::string>{});
}

TEST_CASE("min_radius answers its struct on every branch",
          "[remote][contract][inspect]") {
  std::set<std::string> reached;
  const auto read = [&](const partmeasure::RadiusReading& r) {
    INFO(r.detail.dump(2));
    json answer;
    REQUIRE_NOTHROW(answer = remote::readback::MinRadius(r));
    JsonPaths(answer, "", reached);
  };
  Document box;
  box.AddFeature(
      std::make_unique<BoxFeature>("Box", glm::dvec3(0.0), 20.0, 20.0, 20.0));
  REQUIRE(box.Regenerate());
  read(partmeasure::MinRadius(box, json::object())); // a sharp edge
  // Nothing convex faces that way.
  read(partmeasure::MinRadius(
      box, json{{"facing", {1.0, 1.0, 1.0}}, {"within_deg", 1.0}}));
  // With covers: the edges they cover are counted.
  const std::vector<std::vector<Measure::RadiusCover>> covers(
      box.GetBodies().size());
  read(partmeasure::MinRadius(box, json::object(), &covers));
  Document ball;
  ball.AddFeature(
      std::make_unique<SphereFeature>("Ball", glm::dvec3(0.0), 8.0));
  REQUIRE(ball.Regenerate());
  read(partmeasure::MinRadius(ball, json::object())); // a convex face
  std::set<std::string> declared = StructPaths<remote::MinRadiusRow>("");
  // `fasteners` is the handler's own, beside the reading.
  declared.erase("fasteners");
  CHECK(Unreached(declared, reached) == std::set<std::string>{});
}

// --- a shell's laminate
// -------------------------------------------------------

TEST_CASE("A layup answers its struct with every material's keys",
          "[remote][contract][shell]") {
  fem::Layup layup;
  layup.reference = {0.0, 1.0, 0.0};
  // Every way a ply material is written: stiffness alone, with strengths,
  // a core whose shear strength is isotropic or by direction, a core's
  // flatwise modulus.
  for (int k = 0; k < 4; ++k) {
    fem::PlyMaterialSpec m;
    m.name = "m" + std::to_string(k);
    m.e1Gpa = 70.0;
    m.e2Gpa = 5.0;
    m.g12Gpa = 3.0;
    m.nu12 = 0.3;
    m.g13Gpa = 3.0;
    m.g23Gpa = 2.0;
    m.densityKgM3 = 1500.0;
    m.strengths = k == 1;
    m.xtMpa = m.xcMpa = m.ytMpa = m.ycMpa = m.s12Mpa = 100.0;
    m.coreStrengths = k >= 2;
    m.coreShearIsotropic = k == 2;
    m.tauLMpa = 1.0;
    m.tauWMpa = 0.5;
    m.e3Gpa = k == 3 ? 0.1 : 0.0;
    layup.materials.push_back(m);
    layup.plies.push_back({m.name, 0.25, 45.0 * k, k >= 2});
  }
  const json written = DocumentIO::LayupToJson(layup);
  json answer;
  REQUIRE_NOTHROW(answer = remote::readback::Layup(layup));
  CHECK(answer == written);
  std::set<std::string> reached;
  JsonPaths(answer, "", reached);
  // A map's keys are the caller's names, so its paths are by value.
  std::set<std::string> declared;
  for (const std::string& p : StructPaths<remote::SimLayup>(""))
    declared.insert(p);
  std::set<std::string> reachedByValue;
  for (const std::string& p : reached) {
    std::string q = p;
    for (int k = 0; k < 4; ++k) {
      const std::string name = "materials.m" + std::to_string(k);
      if (q.rfind(name, 0) == 0)
        q = "materials" + q.substr(name.size());
    }
    reachedByValue.insert(q);
  }
  for (const std::string& p : StructPaths<remote::SimPlyMaterial>("materials"))
    declared.insert(p);
  CHECK(Unreached(declared, reachedByValue) == std::set<std::string>{});
}

TEST_CASE("StudyFixParams reads back every check_study fix shape cleanly",
          "[rpc][results]") {
  // Every fix a check can offer goes through fem::OfferFix (FemCheck.cpp;
  // test_conventions.cpp holds the producers to it), so iterating its
  // shapes is every params object check_study can read back.
  const fem::FixArgs args{.study = 2, .load = 7, .name = "Bracket"};
  std::set<std::string> reached;
  for (int k = 0; k < static_cast<int>(fem::FixShape::Count); ++k) {
    fem::StudyProblem p;
    fem::OfferFix(p, static_cast<fem::FixShape>(k), args);
    INFO("shape " << k << ": " << p.fixMethod << " " << p.fixParams.dump());
    REQUIRE_FALSE(p.fixMethod.empty());
    json out;
    REQUIRE_NOTHROW(out = remote::readback::StudyFixParams(p.fixParams));
    CHECK(out == p.fixParams);
    JsonPaths(out, "", reached);
  }
  // `load_cases` is offered null alone (the caller writes the list), so the
  // rows inside it, set_study's own, are never read back from a fix.
  std::set<std::string> declared;
  for (const std::string& path : StructPaths<remote::StudyFixParams>(""))
    if (path.rfind("load_cases[]", 0) != 0)
      declared.insert(path);
  CHECK(Unreached(declared, reached) == std::set<std::string>{});
  CHECK_THROWS_AS(remote::readback::StudyFixParams(json{{"bogus", 1}}),
                  std::logic_error);
}

// --- the decoder itself -----------------------------------------------------

namespace readback_planted {
struct Inner {
  int n;
  std::optional<std::string> note;
};
LOBOLE_RESULT(Inner, n, note)
struct Outer {
  bool ok;
  uint64_t id;
  double x_mm;
  std::array<double, 2> pair;
  std::vector<Inner> rows;
  remote::Nullable<Inner> maybe;
  std::variant<Inner, std::string> either;
};
LOBOLE_RESULT(Outer, ok, id, x_mm, pair, rows, maybe, either)
struct Open {
  std::string kind;
  remote::FreeObject more;
};
LOBOLE_RESULT_OPEN(Open, kind)
} // namespace readback_planted

TEST_CASE("The read-back decoder refuses every way JSON can miss its struct",
          "[rpc][results]") {
  using readback_planted::Open;
  using readback_planted::Outer;
  const json good = {{"ok", true},
                     {"id", 7},
                     {"x_mm", 1.5},
                     {"pair", {1.0, 2.0}},
                     {"rows", {{{"n", 1}}, {{"n", 2}, {"note", "two"}}}},
                     {"maybe", nullptr},
                     {"either", "text"}};
  Outer v{};
  REQUIRE_NOTHROW(v = remote::ReadBackStrict<Outer>(good, "planted"));
  CHECK(remote::Answer(v) == good);
  CHECK(std::holds_alternative<std::string>(v.either));
  json inner = good;
  inner["either"] = {{"n", 3}};
  inner["maybe"] = {{"n", 4}};
  REQUIRE_NOTHROW(v = remote::ReadBackStrict<Outer>(inner, "planted"));
  CHECK(std::holds_alternative<readback_planted::Inner>(v.either));
  CHECK(v.maybe.has_value());

  // Each mutation of the good answer is refused, naming the place.
  const auto refused = [&](const char* what, auto mutate) {
    INFO(what);
    json j = good;
    mutate(j);
    CHECK_THROWS_AS(remote::ReadBackStrict<Outer>(j, "planted"),
                    std::logic_error);
  };
  refused("an unknown key", [](json& j) { j["undeclared"] = 1; });
  refused("an unknown nested key",
          [](json& j) { j["rows"][0]["undeclared"] = 1; });
  refused("a required key missing", [](json& j) { j.erase("x_mm"); });
  refused("a nested required key missing",
          [](json& j) { j["rows"][1].erase("n"); });
  refused("a bool as a number", [](json& j) { j["ok"] = 1; });
  refused("a fraction as an integer", [](json& j) { j["id"] = 1.5; });
  refused("a negative as unsigned", [](json& j) { j["id"] = -1; });
  refused("a string as a number", [](json& j) { j["x_mm"] = "1"; });
  refused("an array of the wrong length",
          [](json& j) { j["pair"] = {1.0, 2.0, 3.0}; });
  refused("an object as an array", [](json& j) { j["rows"] = json::object(); });
  refused("a scalar as a struct", [](json& j) { j["maybe"] = 3; });
  refused("no alternative of a variant", [](json& j) { j["either"] = 3; });
  refused("an optional key as null",
          [](json& j) { j["rows"][1]["note"] = nullptr; });

  // An open struct keeps what it does not list; a partial read fills what
  // the JSON has and leaves the rest.
  const json open = {{"kind", "k"}, {"extra", {1, 2}}};
  CHECK(remote::Answer(remote::ReadBackStrict<Open>(open, "open")) == open);
  Outer partial{};
  partial.x_mm = 9.0;
  remote::ReadBackPartial(json{{"ok", true}, {"other", 1}}, partial);
  CHECK(partial.ok);
  CHECK(partial.x_mm == 9.0);
  CHECK_THROWS_AS(remote::ReadBackPartial(json{{"ok", 1}}, partial),
                  std::logic_error);
}

// A requirement's detail is its measure kind's struct, read by the kind:
// every kind of the kind table has a row, each struct it may answer reads
// back as it was written, and a key its struct lacks throws -- but a
// reported requirement's, whose other keys are the caller's.
TEST_CASE("A requirement's detail answers its measure kind's struct",
          "[remote][requirements]") {
  using remote::readback::RequirementDetail;
  for (const char* kind : req::kMeasureKinds) {
    DYNAMIC_SECTION(kind) {
      const std::vector<json> shapes =
          remote::readback::RequirementDetailShapes(kind);
      CHECK(RequirementDetail(kind, json::object()).is_null());
      if (shapes.empty())
        CHECK_THROWS_AS(RequirementDetail(kind, json{{"anything", 1}}),
                        std::logic_error);
      for (const json& shape : shapes) {
        if (!shape.empty())
          CHECK(RequirementDetail(kind, shape) == shape);
        json planted = shape;
        planted["no_such_key"] = 1;
        if (std::string(kind) == "reported")
          CHECK(RequirementDetail(kind, planted) == planted);
        else
          CHECK_THROWS_AS(RequirementDetail(kind, planted), std::logic_error);
      }
    }
  }
  CHECK_THROWS_AS(RequirementDetail("no_such_kind", json{{"a", 1}}),
                  std::logic_error);
}

// A beam study's worst member over every member, with one bent member
// that is compressed and so cannot be judged for buckling: its detail
// names that member (`not_judged`) and reads back as the study_result
// row's. It threw "`not_judged` is not a field" on every frame with a
// bent hoop.
TEST_CASE("A beam reading's members not judged read back as its detail",
          "[remote][requirements]") {
  const fem::beam::MemberQuantity* q =
      fem::beam::MemberQuantityOf("buckling_ratio");
  REQUIRE(q != nullptr);
  fem::beam::MemberReadings c;
  c.caseName = "braking";
  c.rows = {{"Front bulkhead", 0.4, true}, {"Main hoop", std::nullopt, true}};
  const fem::beam::BeamQuantityReading r =
      fem::beam::WorstOverMembers(*q, "", {c});
  REQUIRE(r.detail.contains("not_judged"));
  CHECK(remote::readback::RequirementDetail("study_result", r.detail) ==
        r.detail);
}

// Every key a measure writes into a requirement's detail by name is a key
// of some measure kind's struct: one that is not reaches a caller as "is
// not a field" only when that branch runs (the test above). By name only:
// a detail built whole is the struct's own answer.
TEST_CASE("Every detail key a measure writes is a requirement detail's key",
          "[remote][requirements][conventions]") {
  const std::string text =
      remote::result::TypeText<remote::RequirementDetail>();
  std::set<std::string> keys;
  const std::regex field(R"(([a-z_0-9]+)\??:)");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), field);
       it != std::sregex_iterator(); ++it)
    keys.insert((*it)[1].str());
  const std::regex write(R"re(detail\["([a-z_0-9]+)"\])re");
  for (const char* file :
       {"src/core/fem/FemBeamStudy.cpp", "src/core/PartMeasures.cpp",
        "src/core/DesignSweep.cpp", "src/remote/RemoteRequirements.cpp"}) {
    std::ifstream in(std::filesystem::path(TestSourceDir()) / file);
    REQUIRE(in);
    const std::string src((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
    for (auto it = std::sregex_iterator(src.begin(), src.end(), write);
         it != std::sregex_iterator(); ++it) {
      const std::string key = (*it)[1].str();
      INFO(file << " writes detail[\"" << key << "\"]");
      CHECK(keys.count(key) == 1);
    }
  }
}
