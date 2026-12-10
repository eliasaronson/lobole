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

#include "bearing_fixtures.h"
#include "mesh_fixtures.h"

#include "core/Attachment.h"
#include "core/SheetMetal.h"
#include "core/catalog/Catalog.h"
#include "core/features/BearingFeature.h"
#include "core/features/ImportFeature.h"
#include "core/io/RecognitionJson.h"
#include "core/io/Serialization.h"
#include "core/io/Settings.h"
#include "core/tube/Rules.h"
#include "remote/AnswerReadBack.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteHelpers.h"
#include "remote/results/AssemblyResults.h"
#include "remote/results/DispatchResults.h"
#include "ui/BearingActions.h"
#include "ui/RetainingRingActions.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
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
