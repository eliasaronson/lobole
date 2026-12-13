// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a bolt carries in an assembly
// (docs/parts/README.md#what-a-bolt-carries): the joint derived from the stack
// a placed screw stands in, its preload as stated on the occurrence, and the
// rows under a stated load -- against the hand numbers of
// tests/test_bolt_joint.cpp's method.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cad/CADMaterials.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/fem/FemSolver.h" // StudyRuntime, InterfaceForce
#include "core/fem/SimDocument.h"
#include "core/parts/BoltJoint.h"
#include "remote/RemoteRequirements.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BoltLoads.h"
#include "ui/DocumentSlots.h"
#include "ui/SimRunActions.h"
#include "ui/VariableActions.h" // GlobalUndo

#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using nlohmann::json;

namespace {

ui::AppState MakeHeadlessState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  return state;
}

uint64_t AddPlate(ui::AppState& state, const std::string& name, double w,
                  double d, double t) {
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  auto box = std::make_unique<BoxFeature>("Box", glm::vec3(0.0f), w, d, t);
  box->SetMaterial("steel");
  state.document->AddFeature(std::move(box));
  return state.parts[tab].id;
}

const parts::BoltRow* Row(const ui::BoltCheck& b, const std::string& check,
                          const std::string& layer = {}) {
  for (const parts::BoltRow& r : b.result.rows)
    if (r.check == check && (layer.empty() || r.layer == layer))
      return &r;
  return nullptr;
}

double SteelModulus() {
  return CADMaterials::MaterialLibrary::GetMaterial(
             CADMaterials::MaterialType::STEEL)
             .youngGPa *
         1000.0;
}

// Two 60 x 60 x 10 steel plates, the upper on the lower, an M8 8.8 through
// their middle with a nut: the stack tests/test_bolt_joint.cpp works by
// hand, placed.
struct TwoPlateJoint {
  ui::AppState state = MakeHeadlessState();
  uint64_t lowerId = 0, upperId = 0;
  size_t assemblyTab = 0;
  uint64_t lower = 0, upper = 0, screw = 0;
  std::vector<uint64_t> screws;
  explicit TwoPlateJoint(const std::string& cls = "8.8",
                         const std::vector<glm::dvec3>& at = {
                             glm::dvec3(30.0, 30.0, 20.0)}) {
    lowerId = AddPlate(state, "Lower", 60, 60, 10);
    upperId = AddPlate(state, "Upper", 60, 60, 10);
    assemblyTab = ui::AddAssembly(state, "Stack");
    ui::SetActivePart(state, assemblyTab);
    const auto place = [&](uint64_t part, const char* name, double z,
                           bool fixed) {
      Occurrence occ;
      occ.partId = part;
      occ.name = name;
      occ.fixed = fixed;
      occ.material = "steel";
      occ.position = glm::dvec3(0.0, 0.0, z);
      return state.assembly->AddOccurrence(occ);
    };
    lower = place(lowerId, "Lower", 0.0, true);
    upper = place(upperId, "Upper", 10.0, false);
    for (const glm::dvec3& p : at) {
      ui::ThroughPick pick;
      pick.occurrence = upper;
      pick.atMm = p;
      pick.holes = "drill";
      ui::FastenerRequest req;
      req.standard = "iso4762";
      req.size = "M8";
      req.nut = "iso4032";
      req.propertyClass = cls;
      const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
      INFO(fit.why);
      REQUIRE(fit.ok);
      screws.push_back(fit.occurrence);
    }
    screw = screws.front();
  }
};

// The requirements RPCs in-process, as a client's call runs them.
json ReqCall(ui::AppState& state, const std::string& method,
             const json& params) {
  remote::RpcParams p{params};
  auto r = remote::HandleRequirementsRpc(state, method, p);
  REQUIRE(r.has_value());
  return *r;
}

// The requirement's row as list_requirements answers it: its detail read
// back into ReqFasteners (remote/RequirementDetail.h), which throws on a key
// the measure writes that the struct lacks.
json ReqRow(ui::AppState& state, uint64_t id) {
  const json listed = ReqCall(state, "list_requirements", json::object());
  for (const json& r : listed.at("requirements"))
    if (r.at("id") == id)
      return r;
  FAIL("no requirement " << id);
  return {};
}

uint64_t AddFastenersReq(TwoPlateJoint& j, const std::string& name,
                         json measure) {
  measure["kind"] = "fasteners";
  measure["document"] = j.state.parts[j.assemblyTab].id;
  return ReqCall(j.state, "add_requirement",
                 {{"name", name},
                  {"measure", measure},
                  {"bound", {{"kind", "pass"}}}})
      .at("id")
      .get<uint64_t>();
}

json CheckReq(TwoPlateJoint& j, uint64_t id) {
  ReqCall(j.state, "check_requirements", {{"ids", {id}}});
  return ReqRow(j.state, id);
}

} // namespace

TEST_CASE("A bolt through two plates is judged under a stated load",
          "[bolts][parts][actions]") {
  TwoPlateJoint j;
  const Occurrence* s = j.state.assembly->FindById(j.screw);
  REQUIRE(s != nullptr);
  CHECK_THAT(s->name, ContainsSubstring("- 8.8"));

  ui::BoltLoadsRequest req;
  req.stated.push_back({{j.screw}, false, 6000.0, 3000.0});
  req.slipFriction = 0.2;
  std::string why;
  const auto rep = ui::CheckBoltLoads(j.state, req, &why);
  INFO(why);
  REQUIRE(rep);
  REQUIRE(rep->bolts.size() == 1);
  const ui::BoltCheck& b = rep->bolts[0];
  INFO(b.why);
  REQUIRE(b.why.empty());
  CHECK(b.interfaces == std::vector<std::string>{"Upper / Lower"});
  CHECK_THAT(b.result.grip, WithinAbs(20.0, 1e-3));
  // Default preload 0.75 x 580 x 36.6 = 15 921 N.
  REQUIRE(b.result.preloadN);
  CHECK_THAT(*b.result.preloadN, WithinAbs(15921.0, 1e-6));
  // The joint constant from the stack: an ISO 4762 M8 head (d_k 13) and
  // an ISO 4032 M8 nut (s 13) over two 10 mm steel plates, fully threaded.
  const double E = SteelModulus();
  const double kb = parts::BoltStiffness(8.0, 36.6, E, 0.0, 20.0);
  const double km =
      parts::MemberStiffness({{10.0, E}, {10.0, E}}, 8.0, 13.0, 13.0);
  REQUIRE(b.result.jointConstant);
  CHECK_THAT(*b.result.jointConstant, WithinRel(kb / (kb + km), 1e-6));
  // Tension F_i + C P against 21 228 N.
  CHECK_THAT(*Row(b, "tension")->value,
             WithinAbs(15921.0 + kb / (kb + km) * 6000.0, 1e-3));
  CHECK(Row(b, "tension")->verdict == "pass");
  // Single shear through the thread: 3000 / 36.6 = 81.97 MPa.
  CHECK(Row(b, "shear")->section == "thread");
  CHECK_THAT(*Row(b, "shear")->value, WithinAbs(3000.0 / 36.6, 1e-6));
  // Bearing in each plate: 3000 / (8 x 10) = 37.5 MPa.
  CHECK_THAT(*Row(b, "bearing", "Upper")->value, WithinAbs(37.5, 1e-6));
  CHECK(Row(b, "bearing", "Lower")->verdict == "pass");
  // The hole is in the middle of the plate: 30 mm to the edge over a 9 mm
  // (ISO 273 normal) hole.
  CHECK_THAT(*Row(b, "edge_distance", "Upper")->value,
             WithinAbs(30.0 / 9.0, 1e-3));
  // Slip: 0.2 x (15 921 - (1 - C) 6000) against 3000.
  CHECK_THAT(
      *Row(b, "slip")->limit,
      WithinAbs(0.2 * (15921.0 - (1.0 - kb / (kb + km)) * 6000.0), 1e-3));
  // 0.2 x (15 921 - 0.85 x 6000) = 2177 N of friction against 3000 N of
  // shear: the joint slips, and is the one row that fails.
  CHECK(Row(b, "slip")->verdict == "fail");
  CHECK(rep->fail == 1);
  CHECK(rep->unchecked == 0);
}

TEST_CASE("A stated tightening is the preload, as one undo step",
          "[bolts][parts][actions]") {
  TwoPlateJoint j;
  // 20 N m at friction 0.12: F_M = 20 000 / (0.16 x 1.25 + 0.58 x 7.1881 x
  // 0.12 + 0.12 x (13 + 9) / 4) = 20 000 / 1.360292 = 14 702.8 N.
  BoltTightening t;
  t.torqueNm = 20.0;
  t.friction = 0.12;
  std::string why;
  REQUIRE(ui::SetFastenerTightening(j.state, j.screw, t, &why));
  ui::BoltLoadsRequest req;
  req.stated.push_back({{j.screw}, false, 1000.0, 0.0});
  auto rep = ui::CheckBoltLoads(j.state, req, &why);
  REQUIRE(rep);
  REQUIRE(rep->bolts[0].result.preloadN);
  CHECK_THAT(*rep->bolts[0].result.preloadN, WithinAbs(14702.8, 0.1));
  CHECK_THAT(rep->bolts[0].result.preloadBasis, ContainsSubstring("VDI 2230"));
  ui::GlobalUndo(j.state);
  CHECK_FALSE(j.state.assembly->FindById(j.screw)->tightening.IsSet());
  // A plate takes none.
  CHECK_FALSE(ui::SetFastenerTightening(j.state, j.lower, t, &why));
  CHECK_THAT(why, ContainsSubstring("not a screw"));
}

TEST_CASE("Bolt loads refuse what they cannot read, and leave unchecked "
          "what they cannot judge",
          "[bolts][parts][actions]") {
  TwoPlateJoint j("");
  std::string why;
  ui::BoltLoadsRequest req;
  req.stated.push_back({{j.screw}, false, 1000.0, 0.0});
  req.stated.push_back({{j.screw}, true, 0.0, 1000.0});
  CHECK_FALSE(ui::CheckBoltLoads(j.state, req, &why));
  CHECK_THAT(why, ContainsSubstring("named by two loads"));
  req.stated = {{{j.lower}, false, 1000.0, 0.0}};
  CHECK_FALSE(ui::CheckBoltLoads(j.state, req, &why));
  CHECK_THAT(why, ContainsSubstring("not a placed screw"));
  req.stated = {{{j.screw}, false, 1000.0, 1000.0}};
  req.slipFriction = 1.5;
  CHECK_FALSE(ui::CheckBoltLoads(j.state, req, &why));
  CHECK_THAT(why, ContainsSubstring("slip_friction"));
  // No class: the rows that read one are unchecked, and say so.
  req.slipFriction.reset();
  const auto rep = ui::CheckBoltLoads(j.state, req, &why);
  REQUIRE(rep);
  const ui::BoltCheck& b = rep->bolts[0];
  CHECK(Row(b, "tension")->verdict == "unchecked");
  CHECK_THAT(Row(b, "tension")->why, ContainsSubstring("no property class"));
  CHECK(Row(b, "slip")->verdict == "unchecked");
  CHECK(Row(b, "bearing")->verdict == "pass");
  CHECK(rep->unchecked > 0);
}

// A `fasteners` requirement (docs/requirements/README.md#fasteners) judged
// through check_requirements on stated loads: the joint that slips fails,
// naming the row; the one that holds passes; and a tightening stated on the
// screw makes the answer stale.
TEST_CASE("A fasteners requirement holds a stated load, and fails the one "
          "that slips",
          "[bolts][requirements]") {
  TwoPlateJoint j;
  const json screws = json::array({j.screw});
  // The first case above: 0.2 x (15 921 - (1 - C) 6000) of friction against
  // 3000 N of shear, and slip is the one row that fails.
  const uint64_t slips = AddFastenersReq(
      j, "slips",
      {{"loads",
        {{{"screws", screws}, {"axial_n", 6000.0}, {"shear_n", 3000.0}}}},
       {"slip_friction", 0.2}});
  json row = CheckReq(j, slips);
  INFO(row.dump());
  CHECK(row.at("state") == "fail");
  const json det = row.at("detail");
  CHECK(det.at("bolts") == 1);
  CHECK(det.at("rows").at("fail") == 1);
  CHECK(det.at("rows").at("unchecked") == 0);
  REQUIRE(det.at("failing").size() == 1);
  CHECK(det.at("failing")[0].at("check") == "slip");
  CHECK(det.at("failing")[0].at("occurrence") == j.screw);
  CHECK(det.at("failing")[0].at("value") == 3000.0);
  CHECK_FALSE(det.contains("unchecked"));
  CHECK_FALSE(det.contains("note"));

  // A tenth of the pull and no shear: every row holds.
  const uint64_t holds =
      AddFastenersReq(j, "holds",
                      {{"loads", {{{"screws", screws}, {"axial_n", 600.0}}}},
                       {"slip_friction", 0.2}});
  row = CheckReq(j, holds);
  INFO(row.dump());
  CHECK(row.at("state") == "pass");
  CHECK(row.at("detail").at("rows").at("fail") == 0);
  CHECK(row.at("detail").at("rows").at("pass") > 0);
  CHECK_FALSE(row.at("detail").contains("failing"));

  // The screw's tightening is an input: stated, the answer is stale.
  BoltTightening t;
  t.torqueNm = 20.0;
  t.friction = 0.12;
  std::string why;
  REQUIRE(ui::SetFastenerTightening(j.state, j.screw, t, &why));
  CHECK(ReqRow(j.state, holds).at("state") == "stale");
}

// A screw with no property class leaves the rows that read one unchecked:
// not a pass, unless the requirement says so -- and then the detail still
// lists every one.
TEST_CASE("A fasteners requirement fails on unchecked rows unless it allows "
          "them",
          "[bolts][requirements]") {
  TwoPlateJoint j("");
  const json loads = {{{"screws", json::array({j.screw})},
                       {"axial_n", 1000.0},
                       {"shear_n", 1000.0}}};
  const uint64_t strict = AddFastenersReq(j, "strict", {{"loads", loads}});
  json row = CheckReq(j, strict);
  INFO(row.dump());
  CHECK(row.at("state") == "fail");
  const json det = row.at("detail");
  CHECK(det.at("rows").at("fail") == 0);
  REQUIRE(det.contains("unchecked"));
  bool tension = false;
  for (const json& u : det.at("unchecked"))
    if (u.at("check") == "tension") {
      tension = true;
      CHECK_THAT(u.at("why").get<std::string>(),
                 ContainsSubstring("no property class"));
    }
  CHECK(tension);
  CHECK(det.at("unchecked").size() ==
        det.at("rows").at("unchecked").get<size_t>());

  const uint64_t allowed = AddFastenersReq(
      j, "allowed", {{"loads", loads}, {"allow_unchecked", true}});
  row = CheckReq(j, allowed);
  INFO(row.dump());
  CHECK(row.at("state") == "pass");
  CHECK(row.at("detail").at("unchecked") == det.at("unchecked"));
}

#ifdef HAVE_NETGEN
namespace {

// The face of a plate whose centroid is at height z in its own frame.
std::string PlateFaceAt(const Document& doc, double z) {
  const Body& b = doc.GetBodies().back();
  for (const auto& [faceIndex, name] : b.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(b, faceIndex);
    if (info && info->kind == "plane" && std::abs(info->centroid.z - z) < 1e-6)
      return name;
  }
  return "";
}

const Document* PartDoc(ui::AppState& state, uint64_t id) {
  for (size_t i = 0; i < state.parts.size(); ++i)
    if (state.parts[i].id == id)
      return static_cast<int>(i) == state.activePart && state.document
                 ? state.document.get()
                 : state.parts[i].doc.get();
  return nullptr;
}

} // namespace

// The plan's study case: two plates, bolted by two M8 8.8 screws, the lower
// one's underside held and the upper one's top pulled up with 4 kN. The
// bonded interface carries the whole pull (statics: nothing else holds the
// upper plate), and the two bolts, placed symmetrically about it, share it
// equally: 2 kN of tension each, no shear.
TEST_CASE("Bolt loads read off a bonded assembly study share its interface",
          "[bolts][parts][fem][slow]") {
  TwoPlateJoint j("8.8",
                  {glm::dvec3(15.0, 30.0, 20.0), glm::dvec3(45.0, 30.0, 20.0)});
  const std::string bottom = PlateFaceAt(*PartDoc(j.state, j.lowerId), 0.0);
  const std::string top = PlateFaceAt(*PartDoc(j.state, j.upperId), 10.0);
  REQUIRE_FALSE(bottom.empty());
  REQUIRE_FALSE(top.empty());

  std::string why;
  const size_t at = ui::OpenSimulationFor(j.state, j.assemblyTab, &why);
  INFO(why);
  REQUIRE(at != SIZE_MAX);
  const uint64_t simSlot = j.state.parts[at].id;
  fem::SimDocument* sim = ui::SimBySlotId(j.state, simSlot);
  REQUIRE(sim != nullptr);
  sim->SetRoles({{j.upper, fem::ParticipantRole::Meshed, ExprValue{0.0}},
                 {j.lower, fem::ParticipantRole::Bonded, ExprValue{0.0}}});
  sim->SetMesh({ExprValue{5.0}, {}});
  fem::Study study;
  study.name = "Pull";
  study.converge = fem::ConvergeMode::Never;
  fem::Load fixed;
  fixed.id = 101;
  fixed.type = fem::LoadType::Fixed;
  fixed.face = ElementRef{0, bottom};
  fixed.occurrenceId = j.lower;
  study.loads.push_back(fixed);
  fem::Load pull;
  pull.id = 102;
  pull.type = fem::LoadType::Force;
  pull.face = ElementRef{0, top};
  pull.magnitude = 4000.0;
  pull.direction = glm::dvec3(0, 0, 1);
  pull.occurrenceId = j.upper;
  study.loads.push_back(pull);
  const uint64_t studyId = sim->AddStudy(study.name).id;
  study.id = studyId;
  REQUIRE(sim->ReplaceStudy(std::move(study)));

  // Not solved yet: refused, not read as no load.
  ui::SetActivePart(j.state, j.assemblyTab);
  ui::BoltLoadsRequest req;
  req.study = ui::StudyBoltLoads{studyId, std::nullopt, std::nullopt};
  CHECK_FALSE(ui::CheckBoltLoads(j.state, req, &why));
  CHECK_THAT(why, ContainsSubstring("no result"));

  std::string err;
  REQUIRE(ui::RunSimStudyAndCache(j.state, simSlot, studyId, &err));
  INFO(err);
  const fem::StudyRuntime* rt = sim->StudyResults(studyId);
  REQUIRE(rt != nullptr);
  REQUIRE(rt->bodies.size() == 1);
  const fem::FemResults& res = rt->bodies[0].results;
  REQUIRE(res.interfacesRead);
  REQUIRE(res.interfaces.size() == 1);
  // The force on the upper plate (the higher id) from the lower: the pull,
  // held back.
  const fem::FemResults::InterfaceForce& f = res.interfaces[0];
  CHECK(f.occurrenceA == j.lower);
  CHECK(f.occurrenceB == j.upper);
  CHECK_THAT(f.forceN.z, WithinRel(-4000.0, 0.01));
  CHECK_THAT(f.forceN.x, WithinAbs(0.0, 40.0));
  CHECK_THAT(f.forceN.y, WithinAbs(0.0, 40.0));

  ui::SetActivePart(j.state, j.assemblyTab);
  const auto rep = ui::CheckBoltLoads(j.state, req, &why);
  INFO(why);
  REQUIRE(rep);
  CHECK(rep->study == "Pull");
  REQUIRE(rep->bolts.size() == 2);
  for (const ui::BoltCheck& b : rep->bolts) {
    INFO(b.why);
    CHECK(b.why.empty());
    CHECK_THAT(b.axialN, WithinRel(2000.0, 0.02));
    REQUIRE(b.planeShearN.size() == 1);
    CHECK(b.planeShearN[0] < 40.0);
    CHECK(Row(b, "tension")->verdict == "pass");
    CHECK(Row(b, "separation")->verdict == "pass");
  }

  // The assembly moved: the result is stale, and refused as such.
  j.state.assembly->FindById(j.upper)->position.x += 1.0;
  j.state.assembly->BumpVersion();
  CHECK_FALSE(ui::CheckBoltLoads(j.state, req, &why));
  CHECK_THAT(why, ContainsSubstring("stale"));
}
// The same pull held by a `fasteners` requirement whose loads come from the
// study (docs/requirements/README.md#fasteners): check_requirements solves
// the study first, the row passes with the study named, and an edit to the
// study's load makes it stale -- the answer was read off a result that no
// longer stands.
TEST_CASE("A fasteners requirement reads its loads off a study it solves "
          "first, and goes stale when the load is edited",
          "[bolts][requirements][fem][slow]") {
  TwoPlateJoint j("8.8",
                  {glm::dvec3(15.0, 30.0, 20.0), glm::dvec3(45.0, 30.0, 20.0)});
  const std::string bottom = PlateFaceAt(*PartDoc(j.state, j.lowerId), 0.0);
  const std::string top = PlateFaceAt(*PartDoc(j.state, j.upperId), 10.0);
  REQUIRE_FALSE(bottom.empty());
  REQUIRE_FALSE(top.empty());
  std::string why;
  const size_t at = ui::OpenSimulationFor(j.state, j.assemblyTab, &why);
  INFO(why);
  REQUIRE(at != SIZE_MAX);
  const uint64_t simSlot = j.state.parts[at].id;
  fem::SimDocument* sim = ui::SimBySlotId(j.state, simSlot);
  REQUIRE(sim != nullptr);
  sim->SetRoles({{j.upper, fem::ParticipantRole::Meshed, ExprValue{0.0}},
                 {j.lower, fem::ParticipantRole::Bonded, ExprValue{0.0}}});
  sim->SetMesh({ExprValue{5.0}, {}});
  fem::Study study;
  study.name = "Pull";
  study.converge = fem::ConvergeMode::Never;
  fem::Load fixed;
  fixed.id = 101;
  fixed.type = fem::LoadType::Fixed;
  fixed.face = ElementRef{0, bottom};
  fixed.occurrenceId = j.lower;
  study.loads.push_back(fixed);
  fem::Load pull;
  pull.id = 102;
  pull.type = fem::LoadType::Force;
  pull.face = ElementRef{0, top};
  pull.magnitude = 4000.0;
  pull.direction = glm::dvec3(0, 0, 1);
  pull.occurrenceId = j.upper;
  study.loads.push_back(pull);
  const uint64_t studyId = sim->AddStudy(study.name).id;
  study.id = studyId;
  REQUIRE(sim->ReplaceStudy(fem::Study(study)));
  ui::SetActivePart(j.state, j.assemblyTab);

  // Never solved: the requirement runs it, then judges the bolts on it.
  REQUIRE(sim->StudyResults(studyId) == nullptr);
  const uint64_t id = AddFastenersReq(
      j, "pull", {{"loads", {{"study", studyId}}}, {"slip_friction", 0.2}});
  json row = CheckReq(j, id);
  INFO(row.dump());
  CHECK(sim->StudyResults(studyId) != nullptr);
  CHECK(row.at("state") == "pass");
  CHECK(row.at("detail").at("bolts") == 2);
  CHECK(row.at("detail").at("study") == "Pull");
  CHECK(row.at("detail").at("rows").at("fail") == 0);

  // The pull edited: the result it was read off is not this study's any
  // more.
  study.loads[1].magnitude = 40000.0;
  REQUIRE(sim->ReplaceStudy(fem::Study(study)));
  CHECK(ReqRow(j.state, id).at("state") == "stale");
  // Checked again, the study is solved again: 20 kN on each bolt, of which
  // (1 - C) P ~ 17 kN reaches the joint against ~15.9 kN of preload, and
  // the joint opens.
  row = CheckReq(j, id);
  INFO(row.dump());
  CHECK(row.at("state") == "fail");
  bool opens = false;
  for (const json& f : row.at("detail").value("failing", json::array()))
    opens = opens || f.at("check") == "separation";
  CHECK(opens);
}
#endif
