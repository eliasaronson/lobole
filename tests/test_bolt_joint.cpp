// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a bolt carries (docs/parts/README.md#what-a-bolt-carries): the
// property classes, the thread, the tightening, the joint's stiffness, a
// bolt group's shares and every row, each against numbers worked by hand
// from the method the row cites. The hand working is in the comments.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/features/FastenerFeature.h"
#include "core/io/Serialization.h"
#include "core/parts/BoltJoint.h"
#include "core/parts/FastenerTable.h"

#include <cmath>
#include <numbers>
#include <string>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

const parts::BoltRow* Row(const parts::BoltJointResult& r,
                          const std::string& check, int plane = -1,
                          const std::string& layer = {}) {
  for (const parts::BoltRow& row : r.rows)
    if (row.check == check && (plane < 0 || row.plane == plane) &&
        (layer.empty() || row.layer == layer))
      return &row;
  return nullptr;
}

// An M8 through two plates, 10 mm each, of modulus E and yield Sy, a nut
// under the far plate; fully threaded.
parts::BoltJointInput TwoPlates(double E, double Sy, double t = 10.0) {
  parts::BoltJointInput in;
  in.thread = *parts::MetricThread("M8", nullptr);
  in.cls = *parts::ClassFor("8.8", "M8", nullptr);
  in.boltYoungMPa = E;
  in.screwLength = 30.0;
  in.headBearing = 12.0; // 1.5 d, Shigley's washer face
  in.nutBearing = 12.0;
  in.headHole = 9.0;
  for (int i = 0; i < 2; i++) {
    parts::BoltJointInput::Layer l;
    l.name = i == 0 ? "Top" : "Bottom";
    l.thickness = t;
    l.enter = i * t;
    l.youngMPa = E;
    l.yieldMPa = Sy;
    l.bore = 9.0;
    l.edgeDistance = 16.0;
    in.layers.push_back(l);
  }
  return in;
}

} // namespace

TEST_CASE("The stress area table is ISO 898-1's formula", "[bolts][parts]") {
  // ISO 898-1:2013 9.1.6.1: A_s,nom = pi/4 ((d2 + d3)/2)^2 with the basic
  // d2 = d - 0.649519 P and d3 = d - 1.226869 P (ISO 724). Table 4 rounds
  // to three figures, so every row is within half a percent.
  for (const char* size : {"M3", "M4", "M5", "M6", "M8", "M10", "M12", "M16",
                           "M20", "M24", "M30", "M36", "M39"}) {
    INFO(size);
    const auto th = parts::MetricThread(size, nullptr);
    REQUIRE(th);
    CHECK_THAT(th->stressArea,
               WithinRel(parts::StressAreaFormula(th->d, th->pitch), 0.005));
  }
  // M8 x 1.25: d2 = 7.1881, d3 = 6.4664, A_s = 36.6 mm^2.
  const auto m8 = parts::MetricThread("M8", nullptr);
  CHECK_THAT(m8->d2, WithinAbs(7.1881, 1e-4));
  CHECK_THAT(m8->d3, WithinAbs(6.4664, 1e-4));
  CHECK(m8->stressArea == 36.6);
  std::string why;
  CHECK_FALSE(parts::MetricThread("M2", &why));
  CHECK_THAT(why, ContainsSubstring("ISO 898-1 Table 4"));
}

TEST_CASE("A property class is ISO 898-1's or ISO 3506-1's, at its sizes",
          "[bolts][parts]") {
  // ISO 898-1:2013 Table 3: 8.8 has S_p 580 MPa to d = 16 and 600 past it.
  const auto m8 = parts::ClassFor("8.8", "M8", nullptr);
  REQUIRE(m8);
  CHECK(m8->proofMPa == 580.0);
  CHECK(m8->yieldMPa == 640.0);
  CHECK(m8->tensileMPa == 800.0);
  CHECK(parts::ClassFor("8.8", "M16", nullptr)->proofMPa == 580.0);
  CHECK(parts::ClassFor("8.8", "M20", nullptr)->proofMPa == 600.0);
  CHECK(parts::ClassFor("10.9", "M12", nullptr)->proofMPa == 830.0);
  CHECK(parts::ClassFor("12.9", "M12", nullptr)->proofMPa == 970.0);
  // ISO 3506-1 gives no proof stress: the row's "proof" is R_p0.2.
  const auto a2 = parts::ClassFor("A2-70", "M10", nullptr);
  REQUIRE(a2);
  CHECK(a2->proofIsYield);
  CHECK(a2->proofMPa == 450.0);
  CHECK(a2->material == "stainless_steel");

  std::string why;
  CHECK_FALSE(parts::ClassFor("9.8", "M8", &why));
  CHECK_THAT(why, ContainsSubstring("8.8, 10.9, 12.9, A2-70, A4-80"));
  CHECK_FALSE(parts::ClassFor("A2-70", "M30", &why));
  CHECK_THAT(why, ContainsSubstring("ISO 3506-1"));
  CHECK_FALSE(parts::ClassFor("8.8", "1/4-20", &why));
  CHECK_THAT(why, ContainsSubstring("not a metric size"));
}

TEST_CASE("A class is part of a screw's spec and refused where it is not one",
          "[bolts][parts]") {
  FastenerFeature f("", "iso4762", "M8", 30.0);
  f.propertyClass = "8.8";
  CHECK(f.Designation() == "ISO 4762 M8x30 - 8.8");
  Document doc;
  doc.AddFeature(std::make_unique<FastenerFeature>(f));
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK(doc.GetBodies()[0].material == "steel");

  // Stainless class, stainless screw.
  FastenerFeature s("", "iso4762", "M8", 30.0);
  s.propertyClass = "A4-80";
  Document sdoc;
  sdoc.AddFeature(std::make_unique<FastenerFeature>(s));
  REQUIRE(sdoc.GetBodies().size() == 1);
  CHECK(sdoc.GetBodies()[0].material == "stainless_steel");

  // A nut, an unknown class, a size past the standard: no body, and why.
  const auto refused = [](FastenerFeature feature, const char* expect) {
    Document d;
    d.AddFeature(std::make_unique<FastenerFeature>(feature));
    CHECK(d.GetBodies().empty());
    CHECK_THAT(d.GetFeature(0)->GetError(), ContainsSubstring(expect));
  };
  FastenerFeature nut("", "iso4032", "M8", 0.0);
  nut.propertyClass = "8.8";
  refused(nut, "ISO 898-2");
  FastenerFeature unknown("", "iso4762", "M8", 30.0);
  unknown.propertyClass = "8.9";
  refused(unknown, "8.8, 10.9");
  FastenerFeature big("", "iso4762", "M30", 100.0);
  big.propertyClass = "A2-70";
  refused(big, "beyond it");

  // Saved and read back; a class that is not a string is refused.
  const auto j = DocumentIO::FeatureToJson(f);
  CHECK(j.at("property_class") == "8.8");
  const auto back = DocumentIO::FeatureFromJson(j);
  REQUIRE(back);
  CHECK(static_cast<const FastenerFeature&>(*back).propertyClass == "8.8");
  auto bad = j;
  bad["property_class"] = 8.8;
  CHECK_THROWS_WITH(DocumentIO::FeatureFromJson(bad),
                    ContainsSubstring("property_class"));
}

TEST_CASE("Tightening torque is VDI 2230's relation", "[bolts][parts]") {
  // VDI 2230 Part 1: M_A = F_M (0.16 P + 0.58 d2 mu_G + mu_K D_Km / 2).
  // M8: P = 1.25, d2 = 7.18810; mu_G = mu_K = 0.12; an ISO 4762 head
  // (d_w = 13) over a 9 mm hole: D_Km = 11.
  //   0.16 x 1.25            = 0.2
  //   0.58 x 7.18810 x 0.12  = 0.500292
  //   0.12 x 11 / 2          = 0.66
  //   lever                  = 1.360292 mm
  // F_M = 10 kN: M_A = 13 602.9 N mm.
  const auto th = parts::MetricThread("M8", nullptr);
  REQUIRE(th);
  CHECK_THAT(parts::TighteningTorqueNmm(10000.0, *th, 0.12, 0.12, 11.0),
             WithinAbs(13602.9, 0.2));
  CHECK_THAT(parts::PreloadFromTorque(13602.92, *th, 0.12, 0.12, 11.0),
             WithinAbs(10000.0, 0.5));
}

TEST_CASE("A joint's stiffness is Shigley's bolt and frusta",
          "[bolts][parts]") {
  // Shigley eq. 8-22: two equal steel members of total grip l under a
  // washer face of 1.5 d, k_m = 0.5774 pi E d / (2 ln(5 (0.5774 l + 0.5 d)
  // / (0.5774 l + 2.5 d))). The general frusta (eq. 8-20) reduce to it.
  const double E = 207000.0, d = 8.0, l = 20.0;
  const double closed =
      0.5774 * std::numbers::pi * E * d /
      (2.0 * std::log(5.0 * (0.5774 * l + 0.5 * d) / (0.5774 * l + 2.5 * d)));
  const double km =
      parts::MemberStiffness({{10.0, E}, {10.0, E}}, d, 1.5 * d, 1.5 * d);
  CHECK_THAT(km, WithinRel(closed, 2e-4));
  // Split differently, the same grip is the same spring.
  CHECK_THAT(parts::MemberStiffness({{4.0, E}, {16.0, E}}, d, 12.0, 12.0),
             WithinRel(km, 1e-9));
  // Eq. 8-17, a fully threaded M8 in a 20 mm grip: k_b = A_t E / l
  //   = 36.6 x 207 000 / 20 = 378 810 N/mm.
  CHECK_THAT(parts::BoltStiffness(d, 36.6, E, 0.0, l),
             WithinRel(378810.0, 1e-9));
  // A layer with no modulus is no spring at all, not a stiff one.
  CHECK(parts::MemberStiffness({{10.0, E}, {10.0, 0.0}}, d, 12.0, 12.0) == 0.0);
}

TEST_CASE("A bolt group shares a moment by distance from its centroid",
          "[bolts][parts]") {
  // Four bolts at (+-50, +-30) in the XY plane, normal Z.
  const std::vector<glm::dvec3> at = {
      {50, 30, 0}, {-50, 30, 0}, {-50, -30, 0}, {50, -30, 0}};
  const glm::dvec3 n(0, 0, 1);
  // Direct: 8 kN along X shared by count, 2 kN each.
  auto f = parts::ShareGroupLoad(at, n, {8000, 0, 0}, {0, 0, 0});
  for (const glm::dvec3& v : f)
    CHECK_THAT(glm::length(v - glm::dvec3(2000, 0, 0)), WithinAbs(0, 1e-9));
  // Torsion M_z = 1e6 N mm: F_i = M r_i / sum r^2, square to r_i.
  //   r = sqrt(50^2 + 30^2) = 58.3095, sum r^2 = 4 x 3400 = 13 600,
  //   F = 1e6 x 58.3095 / 13 600 = 4287.46 N.
  f = parts::ShareGroupLoad(at, n, {0, 0, 0}, {0, 0, 1e6});
  for (size_t i = 0; i < at.size(); i++) {
    CHECK_THAT(glm::length(f[i]), WithinAbs(4287.46, 0.01));
    CHECK_THAT(glm::dot(f[i], at[i]), WithinAbs(0.0, 1e-6));
  }
  // Their moment is the moment.
  glm::dvec3 m(0.0);
  for (size_t i = 0; i < at.size(); i++)
    m += glm::cross(at[i], f[i]);
  CHECK_THAT(m.z, WithinAbs(1e6, 1e-3));
  // Bending M_x = 2e6 N mm: F_i = M y_i / sum y^2 = 2e6 x 30 / 3600
  //   = 16 666.7 N, tension on +y, compression on -y.
  f = parts::ShareGroupLoad(at, n, {0, 0, 0}, {2e6, 0, 0});
  CHECK_THAT(f[0].z, WithinAbs(16666.67, 0.01));
  CHECK_THAT(f[2].z, WithinAbs(-16666.67, 0.01));
  m = glm::dvec3(0.0);
  for (size_t i = 0; i < at.size(); i++)
    m += glm::cross(at[i], f[i]);
  CHECK_THAT(m.x, WithinAbs(2e6, 1e-3));
  // Two bolts on the X axis carry nothing of a moment about it.
  f = parts::ShareGroupLoad({{50, 0, 0}, {-50, 0, 0}}, n, {0, 0, 0},
                            {2e6, 0, 0});
  CHECK_THAT(glm::length(f[0]) + glm::length(f[1]), WithinAbs(0.0, 1e-9));
}

TEST_CASE("An M8 8.8 in shear: through the thread and through the shank",
          "[bolts][parts]") {
  // V = 5000 N in single shear. Through the thread, on A_t = 36.6:
  //   tau = 136.61 MPa; through the shank, on pi 8^2 / 4 = 50.265:
  //   tau = 99.472 MPa. Limit 0.577 x 580 = 334.66 MPa.
  parts::BoltJointInput in = TwoPlates(207000.0, 235.0);
  in.loaded = true;
  in.planeShearN = {5000.0};
  in.layerForceN = {5000.0, 5000.0};
  auto r = parts::EvaluateBoltJoint(in);
  const parts::BoltRow* shear = Row(r, "shear", 0);
  REQUIRE(shear);
  CHECK(shear->section == "thread");
  CHECK_THAT(*shear->value, WithinAbs(136.61, 0.01));
  CHECK_THAT(*shear->limit, WithinAbs(334.66, 0.01));
  CHECK(shear->verdict == "pass");
  in.plainLength = 15.0; // a plain shank past the interface at 10
  r = parts::EvaluateBoltJoint(in);
  shear = Row(r, "shear", 0);
  CHECK(shear->section == "shank");
  CHECK_THAT(*shear->value, WithinAbs(99.472, 0.001));
  // Default preload 0.75 x 580 x 36.6 = 15 921 N (Shigley eq. 8-31).
  REQUIRE(r.preloadN);
  CHECK_THAT(*r.preloadN, WithinAbs(15921.0, 1e-6));
  CHECK_THAT(r.preloadBasis, ContainsSubstring("8-31"));
  // Combined, through the shank: sigma = 15 921 / 36.6 = 435.0,
  //   tau = 99.472: sqrt(435.0^2 + 3 x 99.472^2) = 467.88 MPa < 580.
  const parts::BoltRow* comb = Row(r, "combined", 0);
  REQUIRE(comb);
  CHECK_THAT(*comb->value, WithinAbs(467.88, 0.01));
  CHECK(comb->verdict == "pass");
}

TEST_CASE("Tension and separation follow the joint constant",
          "[bolts][parts]") {
  // M8 8.8 through two 10 mm steel plates, E = 207 GPa, washer faces 12:
  // k_b = 378 810 N/mm (fully threaded); k_m from the frusta; C = k_b /
  // (k_b + k_m). P = 6000 N: F_b = 15 921 + 6000 C, the separating share
  // (1 - C) 6000 against F_i.
  parts::BoltJointInput in = TwoPlates(207000.0, 235.0);
  in.loaded = true;
  in.axialN = 6000.0;
  const auto r = parts::EvaluateBoltJoint(in);
  REQUIRE(r.jointConstant);
  const double km =
      parts::MemberStiffness({{10.0, 207000.0}, {10.0, 207000.0}}, 8, 12, 12);
  const double C = 378810.0 / (378810.0 + km);
  CHECK_THAT(*r.jointConstant, WithinRel(C, 1e-9));
  CHECK(C > 0.1);
  CHECK(C < 0.3);
  const parts::BoltRow* t = Row(r, "tension");
  REQUIRE(t);
  CHECK_THAT(*t->value, WithinAbs(15921.0 + C * 6000.0, 1e-6));
  CHECK_THAT(*t->limit, WithinAbs(21228.0, 1e-6)); // 580 x 36.6
  CHECK(t->verdict == "pass");
  const parts::BoltRow* sep = Row(r, "separation");
  REQUIRE(sep);
  CHECK_THAT(*sep->value, WithinAbs((1.0 - C) * 6000.0, 1e-6));
  CHECK(sep->verdict == "pass");
  // 30 kN pulls the joint open: (1 - C) 30 000 > 15 921.
  in.axialN = 30000.0;
  const auto open = parts::EvaluateBoltJoint(in);
  CHECK(Row(open, "separation")->verdict == "fail");
  CHECK(Row(open, "tension")->verdict == "fail");
}

TEST_CASE("A slip joint holds at its stated friction, or slips",
          "[bolts][parts]") {
  // Preload stated 10 kN, interface friction 0.2: the clamp resists
  // 0.2 x 10 000 = 2000 N per interface (Shigley eq. 8-25 with P = 0).
  parts::BoltJointInput in = TwoPlates(207000.0, 235.0);
  in.preloadN = 10000.0;
  in.slipFriction = 0.2;
  in.loaded = true;
  in.planeShearN = {1500.0};
  in.layerForceN = {1500.0, 1500.0};
  auto r = parts::EvaluateBoltJoint(in);
  const parts::BoltRow* slip = Row(r, "slip", 0);
  REQUIRE(slip);
  CHECK_THAT(*slip->limit, WithinAbs(2000.0, 1e-9));
  CHECK(slip->verdict == "pass");
  CHECK(r.preloadBasis == "stated");
  in.planeShearN = {2500.0};
  r = parts::EvaluateBoltJoint(in);
  CHECK(Row(r, "slip", 0)->verdict == "fail");
  // No friction stated: unchecked, naming the key.
  in.slipFriction.reset();
  r = parts::EvaluateBoltJoint(in);
  CHECK(Row(r, "slip", 0)->verdict == "unchecked");
  CHECK_THAT(Row(r, "slip", 0)->why, ContainsSubstring("slip_friction"));
}

TEST_CASE("A thin layer fails in bearing; a short thread strips",
          "[bolts][parts]") {
  // 5000 N on an M8 in a 2 mm sheet of yield 235: 5000 / (8 x 2)
  //   = 312.5 MPa > 235.
  parts::BoltJointInput in = TwoPlates(207000.0, 235.0, 2.0);
  in.loaded = true;
  in.planeShearN = {5000.0};
  in.layerForceN = {5000.0, 5000.0};
  auto r = parts::EvaluateBoltJoint(in);
  const parts::BoltRow* bear = Row(r, "bearing", -1, "Top");
  REQUIRE(bear);
  CHECK_THAT(*bear->value, WithinAbs(312.5, 1e-9));
  CHECK(bear->verdict == "fail");
  // Edge distance 16 over a 9 mm hole: 1.78 >= 1.2.
  const parts::BoltRow* edge = Row(r, "edge_distance", -1, "Top");
  REQUIRE(edge);
  CHECK_THAT(*edge->value, WithinAbs(16.0 / 9.0, 1e-12));
  CHECK(edge->verdict == "pass");

  // Tapped into aluminium of yield 240: A_n = pi d L_e (1/2 + 0.57735 x
  // 0.649519) = 0.875 pi d L_e (basic profile). L_e = 8: A_n = 175.93 mm^2,
  // F = 0.577 x 240 x 175.93 = 24 362 N >= 21 228 (proof); L_e = 6:
  // 18 272 N, strips first.
  in = TwoPlates(207000.0, 235.0);
  in.nutBearing = 0.0;
  in.layers[1].tapped = true;
  in.layers[1].yieldMPa = 240.0;
  in.layers[1].engaged = 8.0;
  r = parts::EvaluateBoltJoint(in);
  const parts::BoltRow* strip = Row(r, "stripping");
  REQUIRE(strip);
  CHECK_THAT(*strip->value, WithinAbs(24362.0, 2.0));
  CHECK(strip->bound == "at_least");
  CHECK(strip->verdict == "pass");
  in.layers[1].engaged = 6.0;
  r = parts::EvaluateBoltJoint(in);
  CHECK_THAT(*Row(r, "stripping")->value, WithinAbs(18272.0, 2.0));
  CHECK(Row(r, "stripping")->verdict == "fail");
}

TEST_CASE("A screw with no class is unchecked, never assumed",
          "[bolts][parts]") {
  parts::BoltJointInput in = TwoPlates(207000.0, 235.0);
  in.cls.reset();
  in.classWhy = "'ISO 4762 M8x30' has no property class";
  in.loaded = true;
  in.axialN = 1000.0;
  in.planeShearN = {1000.0};
  in.layerForceN = {1000.0, 1000.0};
  const auto r = parts::EvaluateBoltJoint(in);
  CHECK_FALSE(r.preloadN);
  for (const char* check : {"tension", "separation", "shear", "combined"}) {
    INFO(check);
    const parts::BoltRow* row = Row(r, check);
    REQUIRE(row);
    CHECK(row->verdict == "unchecked");
    CHECK_FALSE(row->value);
  }
  CHECK_THAT(Row(r, "tension")->why, ContainsSubstring("no property class"));
  // What needs no class is still judged: bearing on the plate.
  CHECK(Row(r, "bearing")->verdict == "pass");
  // A layer with no material: its bearing unchecked, naming it.
  in.layers[0].yieldMPa = 0.0;
  in.layers[0].materialWhy = "it has no material";
  const auto r2 = parts::EvaluateBoltJoint(in);
  CHECK(Row(r2, "bearing", -1, "Top")->verdict == "unchecked");
  CHECK_THAT(Row(r2, "bearing", -1, "Top")->why, ContainsSubstring("Top"));
}
