// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The SnapHook feature (docs/modeling/README.md#snap-hook): its arithmetic,
// the body it builds and the names of its faces, what it derives from the
// print and from its catch, each refusal, and the round trip.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/ElementOrigin.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/PrintAllowance.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SnapHookFeature.h"
#include "core/io/Serialization.h"

#include <glm/gtc/matrix_transform.hpp>

#include <cmath>
#include <functional>
#include <numbers>
#include <set>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

// A plate with a hook on its top face, the nose pointing along +X.
struct Plate {
  Document doc;
  ElementRef top;
  glm::dvec3 centre{0.0};
  SnapHookFeature* hook = nullptr;
};

void BuildPlate(Plate& p) {
  auto box =
      std::make_unique<BoxFeature>("Plate", glm::dvec3(0.0), 40.0, 40.0, 40.0);
  p.doc.AddFeature(std::move(box));
  REQUIRE(p.doc.Regenerate());
  const Body& body = p.doc.GetBodies().front();
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    if (info && info->normal.z > 0.999) {
      p.top = {body.createdBy, name};
      p.centre = info->centroid;
    }
  }
  REQUIRE_FALSE(p.top.name.empty());
}

// A hook with every size given: no print is needed to build it.
SnapHookFeature* AddHook(Plate& p) {
  auto hook = std::make_unique<SnapHookFeature>("Hook", p.top);
  hook->toward = {1.0, 0.0, 0.0};
  hook->length = ExprValue{12.0};
  hook->thickness = ExprValue{2.0};
  hook->undercut = ExprValue{1.0};
  p.hook = hook.get();
  p.doc.AddFeature(std::move(hook));
  return p.hook;
}

SnapHookFeature* Hook(Document& doc) {
  for (size_t i = 0; i < doc.FeatureCount(); ++i)
    if (auto* h = dynamic_cast<SnapHookFeature*>(doc.GetFeature(i)))
      return h;
  return nullptr;
}

std::optional<Measure::FaceInfo> NamedFace(const Body& body,
                                           const std::string& role) {
  for (const auto& [index, full] : body.elementMap.names) {
    const std::string name = full.substr(0, full.find(';'));
    if (name.size() > role.size() &&
        name.compare(name.size() - role.size(), role.size(), role) == 0 &&
        name[name.size() - role.size() - 1] == '/')
      return Measure::DescribeFaceAt(body, index);
  }
  return std::nullopt;
}

// A PLA profile that states what a hook reads.
printfit::Process Printed(double inLayerPct = 0.0, double acrossPct = 0.0) {
  printfit::Profile prof = *printfit::ProfileFromBuiltin("Test", "fdm", "pla");
  prof.lineWidthMm = 0.4;
  prof.layerHeightMm = 0.25;
  prof.snapStrainInLayerPct = inLayerPct;
  prof.snapStrainAcrossLayersPct = acrossPct;
  if (inLayerPct > 0.0 || acrossPct > 0.0)
    prof.snapStrainSource = "a snap coupon";
  REQUIRE(printfit::ValidateProfile(prof).empty());
  return printfit::FromProfile(prof);
}

std::string ErrorOf(Document& doc) {
  SnapHookFeature* h = Hook(doc);
  return h != nullptr ? h->GetError() : std::string("no hook");
}

} // namespace

TEST_CASE("A snap hook's arithmetic", "[snap_hook]") {
  using namespace snaphook;
  // The concentration is the fit, and falls as the fillet grows.
  CHECK_THAT(Concentration(2.0, 1.0),
             WithinAbs(1.0 + 0.13 * std::pow(2.0, 0.9), 1e-12));
  CHECK(Concentration(2.0, 0.5) > Concentration(2.0, 1.0));
  CHECK(Concentration(2.0, 0.0) == 1.0);

  // A straight beam's taper factor is 1; a tapered one's is the integral.
  CHECK_THAT(TaperFactor(2.0, 2.0), WithinAbs(1.0, 1e-12));
  for (const double tip : {1.9999, 1.5, 1.0, 0.5}) {
    const double a = 1.0 - tip / 2.0;
    double sum = 0.0;
    const int n = 200000;
    for (int i = 0; i < n; ++i) {
      const double s = (i + 0.5) / n;
      sum += (1 - s) * (1 - s) / std::pow(1 - a * s, 3) / n;
    }
    INFO("tip " << tip);
    CHECK_THAT(TaperFactor(2.0, tip), WithinRel(3.0 * sum, 1e-6));
  }

  // The nominal strain is 1.5 t y / L^2; the root's is that where the
  // fillet ends, on the beam the fillet shortened, times the concentration.
  const Strain s = RootStrain(12.0, 2.0, 2.0, 1.0, 1.0);
  CHECK_THAT(s.nominalPct, WithinAbs(100.0 * 1.5 * 2.0 / 144.0, 1e-12));
  CHECK_THAT(s.rootPct, WithinRel(Concentration(2.0, 1.0) * 100.0 * 1.5 * 2.0 *
                                      11.0 / std::pow(11.5, 3),
                                  1e-12));
  // A taper takes strain off the root for the same deflection.
  CHECK(RootStrain(12.0, 2.0, 1.0, 1.0, 1.0).rootPct < s.rootPct);

  // A small deflection is the linear one, with the linear slope; a large
  // one falls short of it.
  const Elastica small = LargeDeflection(100.0, 1.0, 1.0, 0.5);
  CHECK_THAT(small.deflectionMm, WithinRel(0.5, 1e-3));
  CHECK_THAT(small.slopeDeg,
             WithinRel(1.5 * 0.5 / 100.0 * 180.0 / std::numbers::pi, 1e-3));
  const Elastica large = LargeDeflection(100.0, 1.0, 1.0, 50.0);
  CHECK(large.deflectionMm < 47.0);
  CHECK(large.deflectionMm > 35.0);
  // Bisshopp and Drucker's table: P L^2 / (E I) = 1 moves the tip 0.3017 L.
  // Linear theory says 1/3, so that load is "bends it 33.33".
  CHECK_THAT(LargeDeflection(100.0, 1.0, 1.0, 100.0 / 3.0).deflectionMm,
             WithinAbs(30.17, 0.02));

  // The push along the beam, and a face that locks.
  const double ta = std::tan(30.0 * std::numbers::pi / 180.0);
  CHECK_THAT(*AlongForce(10.0, 30.0, 0.3),
             WithinAbs(10.0 * (0.3 + ta) / (1 - 0.3 * ta), 1e-12));
  CHECK_FALSE(AlongForce(10.0, 90.0, 0.3).has_value());
  CHECK_FALSE(AlongForce(10.0, 80.0, 0.3).has_value());
}

TEST_CASE("A snap hook with every size given is built and named",
          "[snap_hook]") {
  Plate p;
  BuildPlate(p);
  const double before = p.doc.GetBodies().front().shape.Volume();
  AddHook(p);
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  REQUIRE(p.doc.GetBodies().size() == 1);
  const Body& body = p.doc.GetBodies().front();
  const SnapHookFeature::Report& r = p.hook->report;
  REQUIRE(r.valid);

  // The sizes not given are ratios of those that were.
  CHECK(r.width == 6.0);
  CHECK(r.rootRadius == 1.0);
  CHECK(r.tipThickness == 2.0);
  CHECK(r.lip == 2.0);
  CHECK(r.insertionDeg == 30.0);
  CHECK(r.retentionDeg == 90.0);
  CHECK(std::set<std::string>(r.derived.begin(), r.derived.end()) ==
        std::set<std::string>{"at_mm", "insertion_deg", "retention_deg",
                              "root_radius_mm", "tip_thickness_mm", "width_mm",
                              "lip_mm"});
  // No print, so no limit and no force: nothing says what it is made of.
  CHECK(r.limitPct == 0.0);
  CHECK(r.flexPlane.empty());
  CHECK(r.deflectionForceN == 0.0);
  const nlohmann::json rep = p.hook->ReportJson();
  CHECK_FALSE(rep.contains("limit_from"));
  CHECK_FALSE(rep.contains("deflection_force_n"));
  CHECK_THAT(rep.at("root_strain_pct").get<double>(),
             WithinRel(snaphook::RootStrain(12, 2, 2, 1, 1).rootPct, 1e-12));

  // The outline's area across the width: the beam to the lip's end, the
  // nose (a ramp, then a flat to the square catch) and the two fillets'
  // corners.
  const double ramp = 1.0 / std::tan(30.0 * std::numbers::pi / 180.0);
  const double area = 14.0 * 2.0 + (2.0 - ramp) * 1.0 + 0.5 * ramp * 1.0 +
                      2.0 * (1.0 - std::numbers::pi / 4.0);
  CHECK_THAT(body.shape.Volume() - before, WithinRel(area * 6.0, 1e-9));

  // Its faces by what they are, where they are.
  const double z0 = p.centre.z;
  const auto face = [&](const char* role) {
    const auto f = NamedFace(body, role);
    INFO(role);
    REQUIRE(f.has_value());
    return *f;
  };
  CHECK(face("catch").kind == "plane");
  CHECK_THAT(face("catch").centroid.z, WithinAbs(z0 + 12.0, 1e-9));
  CHECK_THAT(face("catch").normal.z, WithinAbs(-1.0, 1e-9));
  CHECK_THAT(face("tip").centroid.z, WithinAbs(z0 + 14.0, 1e-9));
  CHECK_THAT(face("land").centroid.x, WithinAbs(p.centre.x + 2.0, 1e-9));
  CHECK(face("ramp").normal.x > 0.1);
  CHECK(face("ramp").normal.z > 0.1);
  CHECK(face("root_fillet_front").kind == "cylinder");
  CHECK_THAT(face("root_fillet_front").radius, WithinAbs(1.0, 1e-9));
  CHECK(face("root_fillet_front").centroid.x > p.centre.x);
  CHECK(face("root_fillet_back").centroid.x < p.centre.x);
  CHECK_THAT(face("flank_front").centroid.x, WithinAbs(p.centre.x + 1.0, 1e-9));
  CHECK_THAT(face("flank_back").centroid.x, WithinAbs(p.centre.x - 1.0, 1e-9));
  CHECK_THAT(
      std::abs(face("flank_left").centroid.y - face("flank_right").centroid.y),
      WithinAbs(6.0, 1e-9));
  // Every name once, and each decodes to its role.
  std::set<std::string> seen;
  int hookFaces = 0;
  for (const auto& [index, name] : body.elementMap.names) {
    CHECK(seen.insert(name).second);
    const topo::ElementOrigin o = topo::DecodeElementName(name);
    INFO(name);
    CHECK(o.ok);
    if (name.ends_with("/catch")) {
      CHECK(o.role == topo::ElementRole::HookCatch);
      ++hookFaces;
    }
    if (name.ends_with("/root_fillet_front"))
      CHECK(o.role == topo::ElementRole::HookRootFillet);
    if (name.ends_with("/flank_left"))
      CHECK(o.role == topo::ElementRole::HookFlank);
  }
  CHECK(hookFaces == 1);

  // The names hold across an edit: a longer hook has the same faces.
  const std::string catchName =
      std::to_string(p.hook->GetId()) + "/" + SnapHookFeature::kCatch;
  REQUIRE(body.elementMap.Resolve(catchName).has_value());
  Hook(p.doc)->length = ExprValue{15.0};
  REQUIRE(p.doc.Regenerate());
  const Body& longer = p.doc.GetBodies().front();
  REQUIRE(longer.elementMap.Resolve(catchName).has_value());
  CHECK_THAT(NamedFace(longer, "catch")->centroid.z,
             WithinAbs(z0 + 15.0, 1e-9));
}

TEST_CASE("A snap hook's catch leans and its beam tapers when asked",
          "[snap_hook]") {
  Plate p;
  BuildPlate(p);
  SnapHookFeature* h = AddHook(p);
  h->retentionDeg = ExprValue{45.0};
  h->tipThickness = ExprValue{1.5};
  h->lip = ExprValue{4.0};
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  const Body& body = p.doc.GetBodies().front();
  const auto c = NamedFace(body, "catch");
  REQUIRE(c);
  // The catch leans back over the beam: it faces the root and the nose's
  // side both.
  CHECK(c->normal.z < -0.5);
  CHECK(c->normal.x > 0.5);
  const auto back = NamedFace(body, "flank_back");
  REQUIRE(back);
  // The back closes in toward the tip, so it looks a little along the beam.
  CHECK(back->normal.x < -0.9);
  CHECK(back->normal.z > 0.0);
}

TEST_CASE("A snap hook's thickness and undercut come from the print's strain",
          "[snap_hook]") {
  Plate p;
  BuildPlate(p);
  SnapHookFeature* h = AddHook(p);
  h->thickness = ExprValue{0.0}; // derive it
  h->undercut = ExprValue{0.5};
  // Printed with +Z up, the hook stands UP the print direction, which no
  // coupon measures: the material's yield strain, at half.
  p.doc.SetPrintProcess(Printed(2.4, 1.8));
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  {
    const auto& r = Hook(p.doc)->report;
    CHECK(r.flexPlane == "upright");
    CHECK(r.limitFrom == "material");
    CHECK(r.limitPct == 2.9);
    CHECK(r.designFactor == 2.0);
    CHECK_THAT(r.permissiblePct, WithinAbs(1.45, 1e-12));
    CHECK(r.limitSource.find("not measured") != std::string::npos);
  }

  // Lying with its width up the print direction it flexes in the layer
  // plane: the profile's own number, as it is, and whole wall lines.
  printset::PartSettings lying = p.doc.PrintSettings();
  lying.part.direction = glm::dvec3(0.0, 1.0, 0.0);
  p.doc.SetPrintSettings(lying);
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  const auto inLayer = Hook(p.doc)->report;
  CHECK(inLayer.flexPlane == "in_layer");
  CHECK(inLayer.limitFrom == "profile");
  CHECK(inLayer.limitPct == 2.4);
  CHECK(inLayer.designFactor == 1.0);
  CHECK(inLayer.limitSource == "a snap coupon");
  CHECK_THAT(std::remainder(inLayer.thickness, 0.4), WithinAbs(0.0, 1e-9));
  CHECK(inLayer.strain.rootPct <= 2.4);
  // One line more would be over.
  CHECK(snaphook::RootStrain(12.0, inLayer.thickness + 0.4,
                             inLayer.thickness + 0.4,
                             0.5 * (inLayer.thickness + 0.4), 0.5)
            .rootPct > 2.4);
  CHECK(std::count(inLayer.derived.begin(), inLayer.derived.end(),
                   "thickness_mm") == 1);
  CHECK(inLayer.deflectionForceN > 0.0);
  CHECK(Hook(p.doc)->ReportJson().at("within_limit") == true);

  // Its thickness up the print direction: across the layers, the other
  // number, and whole layers.
  lying.part.direction = glm::dvec3(1.0, 0.0, 0.0);
  p.doc.SetPrintSettings(lying);
  REQUIRE(p.doc.Regenerate());
  const auto across = Hook(p.doc)->report;
  CHECK(across.flexPlane == "across_layers");
  CHECK(across.limitPct == 1.8);
  CHECK_THAT(std::remainder(across.thickness, 0.25), WithinAbs(0.0, 1e-9));
  CHECK(across.thickness < inLayer.thickness);

  // A profile that measured more allows a thicker beam: the default is the
  // profile's, not a number of the feature's own.
  p.doc.SetPrintProcess(Printed(2.4, 3.6));
  REQUIRE(p.doc.Regenerate());
  CHECK(Hook(p.doc)->report.thickness > across.thickness);

  // The other way round: a thickness given, the undercut is what puts the
  // root AT the permissible strain.
  Hook(p.doc)->thickness = ExprValue{2.0};
  Hook(p.doc)->undercut = ExprValue{0.0};
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  const auto bent = Hook(p.doc)->report;
  CHECK_THAT(bent.strain.rootPct, WithinRel(3.6, 1e-9));
  CHECK(std::count(bent.derived.begin(), bent.derived.end(), "undercut_mm") ==
        1);
  CHECK_THAT(bent.lip, WithinRel(2.0 * bent.undercut, 1e-12));

  // A design factor of the user's own divides the limit.
  Hook(p.doc)->designFactor = ExprValue{1.5};
  REQUIRE(p.doc.Regenerate());
  CHECK_THAT(Hook(p.doc)->report.strain.rootPct, WithinRel(2.4, 1e-9));
}

TEST_CASE("A snap hook's length comes from what it passes through",
          "[snap_hook]") {
  Plate p;
  BuildPlate(p);
  SnapHookFeature* h = AddHook(p);
  h->length = ExprValue{0.0};
  h->catchThickness = ExprValue{3.0};
  // Without a print there is no gap to add.
  CHECK_FALSE(p.doc.Regenerate());
  CHECK_THAT(ErrorOf(p.doc), ContainsSubstring("set_print_process"));
  const printfit::Process print = Printed();
  p.doc.SetPrintProcess(print);
  REQUIRE(p.doc.Regenerate());
  INFO(ErrorOf(p.doc));
  std::string why;
  const auto gap = printfit::ForBasic(print, printfit::Printed::Gap, 3.0, &why);
  REQUIRE(gap);
  CHECK_THAT(Hook(p.doc)->report.length,
             WithinAbs(3.0 + gap->allowanceMm / 2.0, 1e-12));
  const auto& d = Hook(p.doc)->report.derived;
  CHECK(std::count(d.begin(), d.end(), "length_mm") == 1);
}

TEST_CASE("A snap hook that cannot be built says what to give", "[snap_hook]") {
  const auto refused = [](const std::function<void(Plate&)>& change,
                          const std::string& names) {
    Plate p;
    BuildPlate(p);
    const double before = p.doc.GetBodies().front().shape.Volume();
    // Refused before it is added, on the bodies it would be added to...
    auto hook = std::make_unique<SnapHookFeature>("Hook", p.top);
    hook->toward = {1.0, 0.0, 0.0};
    hook->length = ExprValue{12.0};
    hook->thickness = ExprValue{2.0};
    hook->undercut = ExprValue{1.0};
    p.hook = hook.get();
    change(p);
    INFO("expecting: " << names);
    CHECK_THAT(p.hook->WhyRefusedOn(p.doc.GetBodies(), p.doc),
               ContainsSubstring(names));
    // ... and the same if it is added all the same: broken, nothing built.
    p.doc.AddFeature(std::move(hook));
    CHECK_FALSE(p.doc.Regenerate());
    INFO(ErrorOf(p.doc));
    CHECK_THAT(ErrorOf(p.doc), ContainsSubstring(names));
    CHECK(p.doc.GetBodies().front().shape.Volume() == before);
  };
  refused([](Plate& p) { p.hook->toward = {0.0, 0.0, 1.0}; },
          "IN the face's plane");
  refused([](Plate& p) { p.hook->toward = {1.0, 0.0, 0.2}; },
          "IN the face's plane");
  refused([](Plate& p) { p.hook->at = p.centre + glm::dvec3(0, 0, 1.0); },
          "off the face's plane");
  refused([](Plate& p) { p.hook->at = p.centre + glm::dvec3(19.5, 0, 0); },
          "leaves its face");
  refused([](Plate& p) { p.hook->length = ExprValue{0.0}; }, "length_mm");
  refused(
      [](Plate& p) {
        p.hook->thickness = ExprValue{0.0};
        p.hook->undercut = ExprValue{0.0};
      },
      "thickness_mm or undercut_mm");
  // One of the two left out needs the print's strain.
  refused([](Plate& p) { p.hook->thickness = ExprValue{0.0}; },
          "set_print_process");
  refused([](Plate& p) { p.hook->undercut = ExprValue{2.0}; },
          "not under the beam's thickness at its tip");
  refused([](Plate& p) { p.hook->tipThickness = ExprValue{3.0}; },
          "tapers toward its tip");
  refused([](Plate& p) { p.hook->lip = ExprValue{0.5}; }, "under the undercut");
  refused(
      [](Plate& p) {
        p.hook->insertionDeg = ExprValue{20.0};
        p.hook->lip = ExprValue{1.5};
      },
      "over lip_mm");
  refused([](Plate& p) { p.hook->insertionDeg = ExprValue{90.0}; },
          "insertion_deg");
  refused([](Plate& p) { p.hook->retentionDeg = ExprValue{120.0}; },
          "retention_deg");
  refused([](Plate& p) { p.hook->designFactor = ExprValue{0.5}; },
          "design_factor");
  refused([](Plate& p) { p.hook->width = ExprValue{-1.0}; }, "width_mm");
  // A material with no yield strain and a profile with no snap strain.
  refused(
      [](Plate& p) {
        p.hook->thickness = ExprValue{0.0};
        p.doc.SetPrintProcess(printfit::Process{"fdm", "tpu", std::nullopt});
      },
      "states no yield strain");
  // The built-in table states no line width to make a beam of.
  refused(
      [](Plate& p) {
        p.hook->thickness = ExprValue{0.0};
        p.doc.SetPrintProcess(printfit::Process{"fdm", "pla", std::nullopt});
      },
      "line_width_mm");
  // An undercut no whole line takes at this length.
  refused(
      [](Plate& p) {
        p.hook->thickness = ExprValue{0.0};
        p.hook->length = ExprValue{3.0};
        p.hook->lip = ExprValue{2.0};
        p.doc.SetPrintProcess(Printed(2.4, 1.8));
        printset::PartSettings s = p.doc.PrintSettings();
        s.part.direction = glm::dvec3(0.0, 1.0, 0.0);
        p.doc.SetPrintSettings(s);
      },
      "no beam of a whole wall line");

  // A curved face.
  {
    Document doc;
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Rod", glm::dvec3(0.0), glm::dvec3(0, 0, 1), 10.0, 30.0));
    REQUIRE(doc.Regenerate());
    const Body& body = doc.GetBodies().front();
    ElementRef wall;
    for (const auto& [index, name] : body.elementMap.names)
      if (const auto info = Measure::DescribeFaceAt(body, index);
          info && info->kind == "cylinder")
        wall = {body.createdBy, name};
    REQUIRE_FALSE(wall.name.empty());
    auto hook = std::make_unique<SnapHookFeature>("Hook", wall);
    hook->toward = {0, 0, 1};
    hook->length = ExprValue{12.0};
    hook->thickness = ExprValue{2.0};
    hook->undercut = ExprValue{1.0};
    doc.AddFeature(std::move(hook));
    CHECK_FALSE(doc.Regenerate());
    CHECK_THAT(ErrorOf(doc), ContainsSubstring("FLAT face"));
  }

  // Not placed yet is incomplete, not broken.
  Plate p;
  BuildPlate(p);
  auto hook = std::make_unique<SnapHookFeature>("Hook", p.top);
  CHECK_THAT(hook->WhyIncomplete(), ContainsSubstring("toward"));
  p.doc.AddFeature(std::move(hook));
  CHECK(p.doc.Regenerate());
}

TEST_CASE("A snap hook over the permissible strain builds and says so",
          "[snap_hook]") {
  Plate p;
  BuildPlate(p);
  AddHook(p); // 2 mm thick bent 1 mm at 12: well past PLA's 1.45 %
  p.doc.SetPrintProcess(Printed());
  REQUIRE(p.doc.Regenerate());
  CHECK(Hook(p.doc)->report.strain.rootPct > 1.45);
  CHECK_THAT(Hook(p.doc)->GetWarning(),
             ContainsSubstring("over the permissible"));
  CHECK(Hook(p.doc)->ReportJson().at("within_limit") == false);
}

TEST_CASE("A snap hook round-trips and refuses what it does not know",
          "[snap_hook][serialization]") {
  Plate p;
  BuildPlate(p);
  SnapHookFeature* h = AddHook(p);
  h->at = p.centre + glm::dvec3(2.0, 3.0, 0.0);
  h->retentionDeg = ExprValue{60.0};
  h->lip = ExprValue{3.0};
  REQUIRE(p.doc.Regenerate());
  const nlohmann::json j = DocumentIO::FeatureToJson(*h);
  CHECK(j.at("type") == "SnapHook");
  CHECK(j.at("length_mm") == 12.0);
  CHECK(j.at("retention_deg") == 60.0);
  CHECK(j.at("toward") == nlohmann::json::array({1.0, 0.0, 0.0}));
  // A size left to be derived is not written.
  CHECK_FALSE(j.contains("width_mm"));
  CHECK_FALSE(j.contains("friction"));
  const auto back = DocumentIO::FeatureFromJson(j);
  const auto* hb = dynamic_cast<const SnapHookFeature*>(back.get());
  REQUIRE(hb != nullptr);
  CHECK(DocumentIO::FeatureToJson(*hb) == j);
  CHECK(hb->face.name == p.top.name);
  REQUIRE(hb->at.has_value());
  CHECK(*hb->at == *h->at);

  nlohmann::json bad = j;
  bad["undercut"] = 1.0;
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("undercut_mm"));
  bad = j;
  bad["toward"] = "x";
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("[x, y, z]"));
  bad = j;
  bad["length_mm"] = "12";
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("length_mm must be a number"));
  bad = j;
  bad["face"]["index"] = 3;
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("index"));
}

TEST_CASE("A snap hook's nose through another part is relieved, and no more",
          "[snap_hook][contact]") {
  Plate p;
  BuildPlate(p);
  AddHook(p); // 12 long, 2 thick, a nose 1 proud over its last 2 mm, 6 wide
  REQUIRE(p.doc.Regenerate());
  const Body& body = p.doc.GetBodies().front();
  REQUIRE(body.snapNoses.size() == 1);
  const SnapNose& nose = body.snapNoses[0];
  CHECK(nose.featureId == p.hook->GetId());
  CHECK(nose.hook == "Hook");
  CHECK(nose.undercut == 1.0);
  CHECK(nose.lip == 2.0);
  CHECK(nose.width == 6.0);
  CHECK(body.elementMap.Resolve(nose.front.name).has_value());
  CHECK(body.elementMap.Resolve(nose.tip.name).has_value());

  // A lug: a box whose low corner is put where the test says, in the
  // hook's own axes from the middle of its root (x the way the nose
  // points, z up the beam).
  Document lugDoc;
  lugDoc.AddFeature(
      std::make_unique<BoxFeature>("Lug", glm::dvec3(0.0), 4.5, 10.0, 1.0));
  REQUIRE(lugDoc.Regenerate());
  glm::dvec3 lo, hi;
  lugDoc.GetBodies().front().shape.GetBoundingBox(lo, hi, true);
  const glm::dvec3 size = hi - lo;
  // Whichever way the box lies, turn it so it is 4.5 along x, 10 along y
  // and 1 up: only its size is read.
  REQUIRE(std::abs(size.x * size.y * size.z - 45.0) < 1e-9);
  const auto lugAt = [&](double x, double z) {
    // Its 10 mm side across the hook's width, centred on it.
    glm::dmat4 turn(1.0);
    glm::dvec3 s = size;
    if (std::abs(s.x - 4.5) > 1e-9 || std::abs(s.z - 1.0) > 1e-9)
      FAIL("the lug box does not lie as built: " << s.x << " " << s.y << " "
                                                 << s.z);
    const glm::dvec3 want(p.centre.x + x, p.centre.y - 5.0, p.centre.z + z);
    return glm::translate(turn, want - lo);
  };
  const auto contact = [&](const glm::dmat4& lug,
                           const glm::dmat4& all = glm::dmat4(1.0)) {
    const auto c = Measure::ContactBetween(p.doc.GetBodies(), all,
                                           lugDoc.GetBodies(), all * lug);
    REQUIRE(c.has_value());
    return *c;
  };

  // Half way into the nose, 12.5 to 13.5 up the beam: the hook bends out
  // of the way of that, so it is no clash, and it is listed.
  Measure::SetContact c = contact(lugAt(1.5, 12.5));
  CHECK(c.volume < 1e-9);
  CHECK_FALSE(c.overlaps);
  REQUIRE(c.snapEngagements.size() == 1);
  CHECK(c.snapEngagements[0].hook == "Hook");
  CHECK(c.snapEngagements[0].hookId == p.hook->GetId());
  CHECK(c.snapEngagements[0].undercut == 1.0);
  CHECK_THAT(c.snapEngagements[0].depth, WithinAbs(0.5, 1e-6));
  CHECK(c.snapEngagements[0].volume > 0.1);
  CHECK_THAT(c.snapVolume, WithinAbs(c.snapEngagements[0].volume, 1e-12));
  CHECK(c.snapEngagements[0].at.x > p.centre.x + 1.5);
  CHECK(c.snapsRefused.empty());
  // InterferenceVolume goes the same way.
  const auto iv = Measure::InterferenceVolume(
      p.doc.GetBodies(), glm::dmat4(1.0), lugDoc.GetBodies(), lugAt(1.5, 12.5));
  REQUIRE(iv.has_value());
  CHECK(*iv < 1e-9);
  // ... and the other way round, and with both carried somewhere else.
  const auto swapped = Measure::ContactBetween(
      lugDoc.GetBodies(), lugAt(1.5, 12.5), p.doc.GetBodies(), glm::dmat4(1.0));
  REQUIRE(swapped.has_value());
  CHECK(swapped->volume < 1e-9);
  CHECK(swapped->snapEngagements.size() == 1);
  glm::dmat4 moved = glm::translate(glm::dmat4(1.0), glm::dvec3(70, -20, 5));
  moved = glm::rotate(moved, 0.7, glm::normalize(glm::dvec3(1, 2, 3)));
  const Measure::SetContact far = contact(lugAt(1.5, 12.5), moved);
  CHECK(far.volume < 1e-9);
  REQUIRE(far.snapEngagements.size() == 1);
  CHECK_THAT(far.snapEngagements[0].depth, WithinAbs(0.5, 1e-6));
  CHECK_THAT(far.snapVolume, WithinRel(c.snapVolume, 1e-6));

  // The whole nose deep, exactly: still the nose's own.
  c = contact(lugAt(1.0, 12.5));
  CHECK(c.volume < 1e-6);
  REQUIRE(c.snapEngagements.size() == 1);
  CHECK_THAT(c.snapEngagements[0].depth, WithinAbs(1.0, 1e-3));

  // Half a millimetre into the BEAM under the nose: deeper than the hook
  // bends. The nose's share is relieved and listed; the rest is a clash,
  // and the hook says why.
  c = contact(lugAt(0.5, 12.5));
  CHECK(c.overlaps);
  // 0.5 x the width x 1, less the micron the nose's box is padded by.
  CHECK_THAT(c.volume, WithinRel(0.5 * 6.0 * 1.0, 3e-3));
  REQUIRE(c.snapEngagements.size() == 1);
  REQUIRE(c.snapsRefused.size() == 1);
  CHECK(c.snapsRefused[0].hook == "Hook");
  CHECK_THAT(c.snapsRefused[0].volume, WithinRel(c.volume, 1e-9));
  CHECK_THAT(c.snapsRefused[0].reason, ContainsSubstring("deeper than"));

  // On the beam below the nose, nowhere near it: a clash like any other,
  // with nothing of the hook's to say.
  c = contact(lugAt(0.5, 5.0));
  CHECK(c.overlaps);
  CHECK_THAT(c.volume, WithinRel(0.5 * 6.0 * 1.0, 1e-3));
  CHECK(c.snapEngagements.empty());
  CHECK(c.snapsRefused.empty());

  // Clear of the hook altogether, half a millimetre off the nose's flat.
  c = contact(lugAt(2.5, 12.0));
  CHECK_FALSE(c.overlaps);
  CHECK(c.snapEngagements.empty());
  CHECK_THAT(c.distance, WithinAbs(0.5, 1e-6));
}

TEST_CASE("A snap hook on a leaning panel takes a toward typed to a few "
          "figures",
          "[snap_hook]") {
  // A panel square to no world axis: a 30 x 30 plate whose top leans 30
  // degrees about X. Its normal is (0, -0.5, 0.866...), and nothing typed to
  // three decimals lies exactly in its plane.
  const double c = std::cos(std::numbers::pi / 6.0);
  const double s = std::sin(std::numbers::pi / 6.0);
  const glm::dvec3 n(0.0, -s, c), u(1.0, 0.0, 0.0);
  Document doc;
  auto sk = std::make_unique<SketchFeature>("Panel",
                                            SketchPlane(glm::dvec3(0.0), n, u));
  sk->AddRectangle({-15, -15}, {15, 15});
  doc.AddFeature(std::move(sk));
  const uint64_t sketchId = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<ExtrudeFeature>("Plate", sketchId, 4.0,
                                                  ExtrudeMode::NewBody));
  REQUIRE(doc.Regenerate());
  const Body& body = doc.GetBodies().front();
  ElementRef top;
  glm::dvec3 centre(0.0);
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    if (info && glm::dot(info->normal, n) > 0.999) {
      top = {body.createdBy, name};
      centre = info->centroid;
    }
  }
  REQUIRE_FALSE(top.name.empty());

  auto hook = std::make_unique<SnapHookFeature>("Hook", top);
  // Up the slope, to three decimals: (0, 0.866, 0.5).
  hook->toward = {0.0, 0.866, 0.5};
  // The centroid to two decimals: within 0.01 mm of the plane.
  hook->at = glm::round(centre * 100.0) / 100.0;
  hook->length = ExprValue{12.0};
  hook->thickness = ExprValue{2.0};
  hook->undercut = ExprValue{1.0};
  doc.AddFeature(std::move(hook));
  const bool built = doc.Regenerate();
  INFO(ErrorOf(doc));
  REQUIRE(built);
  // Built on the plane: the nose is the typed direction taken into it.
  const SnapHookFeature::Report& r = Hook(doc)->report;
  REQUIRE(r.valid);
  CHECK_THAT(glm::dot(r.toward, n), WithinAbs(0.0, 1e-12));
  CHECK_THAT(r.toward.y, WithinAbs(c, 1e-3));
  CHECK_THAT(glm::dot(r.at - centre, n), WithinAbs(0.0, 1e-9));
}
