// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/CurveFeature.h"
#include "core/features/LoftFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SweepFeature.h"

#include "core/SweepCrossing.h"
#include "core/sketch/SketchProfile.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <cstdio>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <memory>
#include <utility>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinRel;

namespace {
uint64_t AddSketch(Document& doc, const SketchPlane& plane, const char* name,
                   const std::vector<sketch::Entity>& ents) {
  auto sk = std::make_unique<SketchFeature>(name, plane);
  for (const auto& e : ents)
    sk->AddEntity(e);
  doc.AddFeature(std::move(sk));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}
} // namespace

TEST_CASE("Sweep a circle along a straight vertical path is a cylinder",
          "[sweep]") {
  Document doc;
  // Profile: circle r=1 on XY (normal +Z) at origin.
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 1.0}});
  // Path: a line on the XZ plane (normal +Y) going up +Z by 10 from origin.
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{0, 0}, {0, 10}}});

  doc.AddFeature(std::make_unique<SweepFeature>("Pipe", prof, path));
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 1.0 * 1.0 * 10.0, 1e-2));
}

TEST_CASE("Sweep a circle along a 3D fit-spline path (curves-3d P1)",
          "[sweep][curve3d]") {
  Document doc;
  // Profile: small circle r=0.5 on XY at the spline's start point.
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.5}});
  auto cv = std::make_unique<CurveFeature>("Path", Curve3DKind::FitSpline);
  cv->points = {{0, 0, 0}, {2, 1, 3}, {5, 0, 6}};
  doc.AddFeature(std::move(cv));
  const uint64_t path = doc.GetFeature(doc.FeatureCount() - 1)->GetId();

  doc.AddFeature(std::make_unique<SweepFeature>("Tube", prof, path));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  // Tube ~ pi*0.5^2 * (spline length). Spline runs at least the chord ~8.5,
  // so volume is comfortably positive.
  CHECK(doc.GetBodies()[0].shape.Volume() > 5.0);
}

TEST_CASE("Sweep a circle along a helix is a coil (curves-3d P1)",
          "[sweep][curve3d]") {
  Document doc;
  const uint64_t prof = AddSketch(
      doc,
      SketchPlane(glm::vec3(2, 0, 0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.2}});
  auto cv = std::make_unique<CurveFeature>("Helix", Curve3DKind::Helix);
  cv->radius = 2.0;
  cv->pitch = 1.0;
  cv->turns = 3.0;
  doc.AddFeature(std::move(cv));
  const uint64_t path = doc.GetFeature(doc.FeatureCount() - 1)->GetId();

  doc.AddFeature(std::make_unique<SweepFeature>("Coil", prof, path));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  // Coil volume ~ pi*0.2^2 * helixLength. helixLength = 3*sqrt((2pi*2)^2+1).
  const double len = 3.0 * std::sqrt(std::pow(2.0 * M_PI * 2.0, 2) + 1.0);
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 0.04 * len, 0.1));
}

TEST_CASE("Guided sweep uses a second curve to orient the section (P3)",
          "[sweep][curve3d]") {
  Document doc;
  // Profile: circle r=0.4 on XY at origin.
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.4}});
  // Spine: straight up +Z by 8 (line on XZ plane).
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{0, 0}, {0, 8}}});
  // Guide: a 3D curve running alongside the spine but curving out in +X.
  auto g = std::make_unique<CurveFeature>("Guide", Curve3DKind::FitSpline);
  g->points = {{1, 0, 0}, {2, 0, 4}, {1, 0, 8}};
  doc.AddFeature(std::move(g));
  const uint64_t guide = doc.GetFeature(doc.FeatureCount() - 1)->GetId();

  auto sw = std::make_unique<SweepFeature>("Guided", prof, path);
  sw->guideId = guide;
  doc.AddFeature(std::move(sw));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 1);
  CHECK(doc.GetBodies()[0].shape.Volume() > 0.0);
}

TEST_CASE("Sweep errors on a missing guide", "[sweep]") {
  Document doc;
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.4}});
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{0, 0}, {0, 8}}});
  auto sw = std::make_unique<SweepFeature>("Bad", prof, path);
  sw->guideId = 99999; // nonexistent
  doc.AddFeature(std::move(sw));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
}

TEST_CASE("Sweep errors on a missing sketch", "[sweep]") {
  Document doc;
  doc.AddFeature(std::make_unique<SweepFeature>("Bad", 111, 222));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(0)->GetError().empty());
}

TEST_CASE("Sweep follows a bent path (all segments, mitred corner)",
          "[sweep]") {
  Document doc;
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.5}});
  // L-path on XZ: up 6 then over 5 (total spine 11).
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{0, 0}, {0, 6}}, sketch::Line{{0, 6}, {5, 6}}});
  doc.AddFeature(std::make_unique<SweepFeature>("Elbow", prof, path));
  REQUIRE(doc.GetBodies().size() == 1);
  // Both segments swept (a MakePipe would stop at the corner near
  // pi*0.25*6), and the corner mitred: what the outer side gains past the
  // corner the inner side loses, so the volume is the section times the
  // spine's length.
  CHECK_THAT(doc.GetBodies()[0].shape.Volume(),
             WithinRel(M_PI * 0.25 * 11.0, 1e-6));
}

// docs/modeling/kernel-cases.md, solidcraft/sweeps/96: an 8 x 5 rectangle
// swept up 30 and across 40 round a sharp corner. The corner was a revolved
// round of the section about the path's corner (2782.83 mm3); mitred, the
// bar is A (l1 + l2) = 40 x 70 and its outer corner reaches 30 + 4.
TEST_CASE("Sweep mitres a sharp corner of its path", "[sweep]") {
  Document doc;
  auto profile = std::make_unique<SketchFeature>(
      "Sec", SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
  profile->AddRectangle({-4, -2.5}, {4, 2.5});
  doc.AddFeature(std::move(profile));
  const uint64_t prof = doc.GetFeature(0)->GetId();
  // On the XZ plane facing -Y, so its V axis is +Z.
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, -1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{0, 0}, {0, 30}}, sketch::Line{{0, 30}, {40, 30}}});
  doc.AddFeature(std::make_unique<SweepFeature>("Bar", prof, path));
  INFO(doc.GetFeature(2)->GetError());
  REQUIRE(doc.GetBodies().size() == 1);
  const CADShape& bar = doc.GetBodies()[0].shape;
  CHECK_THAT(bar.Volume(), WithinRel(2800.0, 1e-9));
  glm::dvec3 lo, hi;
  bar.GetBoundingBox(lo, hi);
  CHECK_THAT(hi.z, WithinRel(34.0, 1e-6));
  CHECK_THAT(lo.x, WithinRel(-4.0, 1e-6));
}

TEST_CASE("Sweep on a degenerate path errors instead of aborting", "[sweep]") {
  // A path sketch whose only segment is zero-length made OCC throw
  // StdFail_NotDone from BRepBuilderAPI_MakeEdge::Edge(), which uncaught
  // aborted the whole process (surfaced by an imported model). It must fail
  // the feature cleanly now.
  Document doc;
  const uint64_t prof = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
      "Prof", {sketch::Circle{{0, 0}, 0.5}});
  const uint64_t path = AddSketch(
      doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
      "Path", {sketch::Line{{2, 3}, {2, 3}}}); // coincident endpoints
  doc.AddFeature(std::make_unique<SweepFeature>("Bad", prof, path));
  CHECK_FALSE(doc.Regenerate());
  CHECK(!doc.GetFeature(2)->GetError().empty());
}

TEST_CASE("A profile with an inner loop sweeps as a ring, straight or bent",
          "[sweep]") {
  // A square ring, 20 outside and 12 inside, on XY at the origin.
  const auto ring = [](Document& doc) {
    auto sk = std::make_unique<SketchFeature>(
        "Ring",
        SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
    sk->AddRectangle({-10, -10}, {10, 10});
    sk->AddRectangle({-6, -6}, {6, 6});
    doc.AddFeature(std::move(sk));
    return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  };
  const double area = 20.0 * 20.0 - 12.0 * 12.0;
  SECTION("straight") {
    Document doc;
    const uint64_t prof = ring(doc);
    const uint64_t path = AddSketch(
        doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
        "Path", {sketch::Line{{0, 0}, {0, 50}}});
    doc.AddFeature(std::make_unique<SweepFeature>("Duct", prof, path));
    REQUIRE(doc.GetBodies().size() == 1);
    CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(area * 50.0, 1e-3));
  }
  SECTION("bent: a line, a quarter turn on R30, a line") {
    Document doc;
    const uint64_t prof = ring(doc);
    const uint64_t path = AddSketch(
        doc, SketchPlane(glm::vec3(0), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)),
        "Path",
        {sketch::Line{{0, 0}, {0, 50}},
         sketch::Arc{{30, 50}, 30.0, M_PI / 2.0, M_PI},
         sketch::Line{{30, 80}, {80, 80}}});
    doc.AddFeature(std::make_unique<SweepFeature>("Duct", prof, path));
    INFO(doc.GetFeature(doc.FeatureCount() - 1)->GetError());
    REQUIRE(doc.GetBodies().size() == 1);
    const double len = 50.0 + 0.5 * M_PI * 30.0 + 50.0;
    // Pappus: the ring's centroid is on the path
    CHECK_THAT(doc.GetBodies()[0].shape.Volume(), WithinRel(area * len, 1e-2));
  }
}

namespace {
// A profile square to a helix of radius 10 and pitch 5 about Z, 3 turns, at
// its start (10, 0, 0); a w x h rectangle is w across the axis, h along the
// path's binormal (nearly the axis).
struct HelixSweep {
  std::unique_ptr<Document> doc = std::make_unique<Document>();
  SweepFeature* sweep = nullptr;
};
HelixSweep SweepAlongHelix(const std::vector<sketch::Entity>& profile,
                           SweepFrame frame = SweepFrame::CorrectedFrenet) {
  HelixSweep out;
  auto cv = std::make_unique<CurveFeature>("Coil", Curve3DKind::Helix);
  cv->radius = 10.0;
  cv->pitch = 5.0;
  cv->turns = 3.0;
  out.doc->AddFeature(std::move(cv));
  const uint64_t path =
      out.doc->GetFeature(out.doc->FeatureCount() - 1)->GetId();
  const glm::vec3 tangent =
      glm::normalize(glm::vec3(0, 2.0 * M_PI * 10.0, 5.0));
  const uint64_t prof = AddSketch(
      *out.doc, SketchPlane(glm::vec3(10, 0, 0), tangent, glm::vec3(1, 0, 0)),
      "Prof", profile);
  auto sw = std::make_unique<SweepFeature>("Flight", prof, path);
  sw->frame = frame;
  out.sweep = sw.get();
  out.doc->AddFeature(std::move(sw));
  return out;
}
HelixSweep SweepRectAlongHelix(double w, double h,
                               SweepFrame frame = SweepFrame::CorrectedFrenet) {
  const double u = w / 2, v = h / 2;
  return SweepAlongHelix(
      {sketch::Line{{-u, -v}, {u, -v}}, sketch::Line{{u, -v}, {u, v}},
       sketch::Line{{u, v}, {-u, v}}, sketch::Line{{-u, v}, {-u, -v}}},
      frame);
}
} // namespace

// Along a helix the turns stand a pitch apart, so a profile reaching
// further than that along the axis sweeps each turn into the next: one
// solid that crosses itself, which the sweep built and BRepCheck passed
// (check_geometry's deep check is what sees it). What counts is the reach
// ALONG the axis, not across it: a flat profile 16 mm wide on a pitch of 5
// is an auger's flight. With frame 'frenet' the section keeps its attitude
// to the axis, and the rectangle 6 mm along the path's binormal reaches
// 6 / cos(helix angle) = 6.02 mm along the axis; the profile is square to
// the path, so a body's volume is the rectangle's area times its centre's
// path (Pappus). The default corrected Frenet frame turns the section about
// the path, 93 degrees over these three turns, which stands the flat
// profile on edge: refused too, saying so. A circle turns into itself.
TEST_CASE("A sweep along a helix whose turns would meet is refused",
          "[sweep][curve3d]") {
  const double path = 3.0 * std::hypot(2.0 * M_PI * 10.0, 5.0);
  for (const auto& [w, h] : {std::pair{4.0, 4.0}, std::pair{16.0, 2.0}}) {
    auto s = SweepRectAlongHelix(w, h, SweepFrame::Frenet);
    REQUIRE(s.doc->Regenerate());
    REQUIRE(s.doc->GetBodies().size() == 1);
    const CADShape& body = s.doc->GetBodies()[0].shape;
    CHECK_THAT(body.Volume(), WithinRel(w * h * path, 1e-3));
    if (w > h) // what a bounding radius against the pitch would refuse
      CHECK(Measure::CheckGeometry(body, {.deep = true}).valid);
  }
  {
    auto s = SweepRectAlongHelix(4.0, 6.0, SweepFrame::Frenet);
    CHECK_FALSE(s.doc->Regenerate());
    const std::string why = s.sweep->GetError();
    CHECK_THAT(why, ContainsSubstring("its pitch, 5 mm"));
    CHECK_THAT(why, ContainsSubstring("the profile spans 6.0"));
    CHECK(s.doc->GetBodies().empty());
  }
  {
    auto s = SweepRectAlongHelix(16.0, 2.0);
    CHECK_FALSE(s.doc->Regenerate());
    const std::string why = s.sweep->GetError();
    CHECK_THAT(why, ContainsSubstring("its pitch, 5 mm"));
    CHECK_THAT(why, ContainsSubstring("the corrected_frenet frame turns the "
                                      "profile 92.6 degrees"));
    CHECK(s.doc->GetBodies().empty());
  }
  {
    auto s = SweepAlongHelix({sketch::Circle{{0, 0}, 2.0}});
    REQUIRE(s.doc->Regenerate());
    REQUIRE(s.doc->GetBodies().size() == 1);
    const CADShape& body = s.doc->GetBodies()[0].shape;
    CHECK_THAT(body.Volume(), WithinRel(M_PI * 4.0 * path, 1e-3));
  }
}

// A sweep along any path is refused where it crosses itself
// (docs/modeling/README.md#a-sweep-that-crosses-itself-is-refused): each
// case's verdict against the deep self-interference check of the body the
// sweep builds without the check. Folds round a tight bend, hairpins,
// a path that loops over itself, flat strips coiled as a clock spring
// (one too thick for its turns), mitred corners and circles lofted along a
// helix; and what must pass: flat profiles wide across a bend, a spring
// whose strips clear, a profile reaching nearly to a bend's centre.

namespace {
// A rectangle w (along x) by h (along y) in the plane through `o` with
// normal `n` and x axis `x`.
TopoDS_Wire RectAt(const gp_Pnt& o, const gp_Dir& n, const gp_Dir& x, double w,
                   double h) {
  const gp_Dir y = n.Crossed(x);
  BRepBuilderAPI_MakePolygon poly;
  for (const auto& [a, b] : {std::pair{-0.5, -0.5}, std::pair{0.5, -0.5},
                             std::pair{0.5, 0.5}, std::pair{-0.5, 0.5}})
    poly.Add(o.Translated(gp_Vec(x) * (a * w) + gp_Vec(y) * (b * h)));
  poly.Close();
  return poly.Wire();
}
TopoDS_Wire CircleAt(const gp_Pnt& o, const gp_Dir& n, double r) {
  return BRepBuilderAPI_MakeWire(
             BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(o, n), r)).Edge())
      .Wire();
}
TopoDS_Wire Spline(const std::vector<gp_Pnt>& pts) {
  Handle(TColgp_HArray1OfPnt) arr =
      new TColgp_HArray1OfPnt(1, static_cast<int>(pts.size()));
  for (size_t i = 0; i < pts.size(); i++)
    arr->SetValue(static_cast<int>(i) + 1, pts[i]);
  GeomAPI_Interpolate interp(arr, false, 1e-7);
  interp.Perform();
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(interp.Curve()).Edge())
      .Wire();
}
TopoDS_Wire Polyline(const std::vector<gp_Pnt>& pts) {
  BRepBuilderAPI_MakePolygon poly;
  for (const gp_Pnt& p : pts)
    poly.Add(p);
  return poly.Wire();
}
TopoDS_Wire HelixWire(double r, double pitch, double turns) {
  std::vector<gp_Pnt> pts;
  const int n = static_cast<int>(turns * 32);
  for (int i = 0; i <= n; i++) {
    const double a = 2 * M_PI * turns * i / n;
    pts.push_back(
        gp_Pnt(r * std::cos(a), r * std::sin(a), pitch * a / (2 * M_PI)));
  }
  return Spline(pts);
}
// Start point and tangent of a spine.
std::pair<gp_Pnt, gp_Dir> StartOf(const TopoDS_Wire& w) {
  BRepTools_WireExplorer ex(w);
  BRepAdaptor_Curve c(ex.Current());
  const bool rev = ex.Orientation() == TopAbs_REVERSED;
  gp_Pnt p;
  gp_Vec d;
  c.D1(rev ? c.LastParameter() : c.FirstParameter(), p, d);
  if (rev)
    d.Reverse();
  return {p, gp_Dir(d)};
}
} // namespace

TEST_CASE("The self-crossing check agrees with the deep check",
          "[sweep][slow]") {
  struct Case {
    std::string name;
    std::vector<TopoDS_Wire> profiles;
    TopoDS_Wire spine;
    SweepFrame frame = SweepFrame::CorrectedFrenet;
  };
  std::vector<Case> cases;
  const auto sweepRect = [&](std::string name, TopoDS_Wire spine, double w,
                             double h, gp_Dir x,
                             SweepFrame f = SweepFrame::CorrectedFrenet) {
    auto [o, t] = StartOf(spine);
    cases.push_back({name, {RectAt(o, t, x, w, h)}, spine, f});
  };
  const auto sweepCircle = [&](std::string name, TopoDS_Wire spine, double r) {
    auto [o, t] = StartOf(spine);
    cases.push_back({name, {CircleAt(o, t, r)}, spine});
  };
  // Straight and gentle.
  sweepRect("rect along line", Polyline({{0, 0, 0}, {0, 0, 50}}), 4, 4,
            gp::DX());
  sweepCircle("circle along gentle spline",
              Spline({{0, 0, 0}, {10, 5, 20}, {0, 10, 40}, {5, 0, 60}}), 2);
  // An arc of radius 5 in XY, from (5,0,0) heading +Y.
  const TopoDS_Wire arc =
      BRepBuilderAPI_MakeWire(
          BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(gp_Pnt(5, 0, 0),
                                                     gp_Pnt(0, 5, 0),
                                                     gp_Pnt(-5, 0, 0))
                                      .Value())
              .Edge())
          .Wire();
  sweepRect("flat 16x1 across the arc's plane (wide along Z)", arc, 1, 16,
            gp::DX());
  sweepRect("flat 16x1 in the arc's plane (wide toward centre)", arc, 16, 1,
            gp::DX());
  sweepRect("flat 8x1 in the arc's plane (reaches 4 of 5)", arc, 8, 1,
            gp::DX());
  sweepRect("flat 11x1 in the arc's plane (reaches 5.5 of 5)", arc, 11, 1,
            gp::DX());
  sweepCircle("circle r4.5 round the r5 arc", arc, 4.5);
  sweepCircle("circle r5.5 round the r5 arc", arc, 5.5);
  // Hairpins: two straights joined by a U, gap g between the straights.
  for (const double g : {3.0, 4.5, 6.0, 10.0}) {
    std::vector<gp_Pnt> pts;
    for (int i = 0; i <= 10; i++)
      pts.push_back(gp_Pnt(0, 0, 30.0 - 3.0 * i));
    for (int i = 1; i < 12; i++) {
      const double a = M_PI * i / 12;
      pts.push_back(gp_Pnt(g / 2 - g / 2 * std::cos(a) + 6 * std::sin(a) * 0, 0,
                           -6 * std::sin(a)));
    }
    for (int i = 0; i <= 10; i++)
      pts.push_back(gp_Pnt(g, 0, 3.0 * i));
    sweepCircle("hairpin gap " + std::to_string(g) + " circle r2", Spline(pts),
                2);
  }
  // A path that loops over itself (a knot-like crossing).
  sweepCircle("looping spline r1",
              Spline({{0, 0, 0},
                      {20, 0, 0},
                      {20, 20, 1},
                      {10, 20, 0.5},
                      {10, -10, 0},
                      {10, -20, 0}}),
              1);
  sweepCircle("looping spline r0.2 (over by 0.5)",
              Spline({{0, 0, 0},
                      {20, 0, 0},
                      {20, 20, 1},
                      {10, 20, 0.5},
                      {10, -10, 0},
                      {10, -20, 0}}),
              0.2);
  // A flat spiral (clock spring), turns 3 mm apart.
  {
    std::vector<gp_Pnt> pts;
    for (int i = 0; i <= 3 * 48; i++) {
      const double a = 2 * M_PI * i / 48;
      const double r = 10 + 3 * a / (2 * M_PI);
      pts.push_back(gp_Pnt(r * std::cos(a), r * std::sin(a), 0));
    }
    const TopoDS_Wire spiral = Spline(pts);
    sweepRect("spring 1 radial x 10 tall", spiral, 1, 10, gp::DX());
    sweepRect("spring 4 radial x 10 tall", spiral, 4, 10, gp::DX());
    sweepRect("spring 2.8 radial x 10 tall", spiral, 2.8, 10, gp::DX());
  }
  // A sharp-cornered polyline.
  sweepRect("rect round sharp corners",
            Polyline({{0, 0, 0}, {0, 0, 20}, {20, 0, 20}, {20, 20, 20}}), 4, 3,
            gp::DX());
  sweepRect("rect round a short leg",
            Polyline({{0, 0, 0}, {0, 0, 20}, {2, 0, 20}, {2, 0, 0}}), 6, 3,
            gp::DY());
  // Helices (for a loft along one).
  {
    const TopoDS_Wire hx = HelixWire(10, 5, 3);
    auto [o, t] = StartOf(hx);
    BRepAdaptor_Curve c(BRepTools_WireExplorer(hx).Current());
    gp_Pnt e;
    gp_Vec d;
    c.D1(c.LastParameter(), e, d);
    for (const double r : {2.0, 2.4, 2.6, 3.5})
      cases.push_back({"loft circles r" + std::to_string(r) + " along helix p5",
                       {CircleAt(o, t, r), CircleAt(e, gp_Dir(d), r)},
                       hx});
    cases.push_back({"loft r1 to r3.5 along helix p5",
                     {CircleAt(o, t, 1), CircleAt(e, gp_Dir(d), 3.5)},
                     hx});
  }
  for (const Case& c : cases) {
    INFO(c.name);
    const auto x = sweepcheck::CrossesItself(
        c.profiles, c.spine, c.frame, TopoDS_Wire(), c.profiles.size() > 1);
    const CADShape body = SweepSectionsAlongSpine(
        c.profiles, c.spine, c.frame, TopoDS_Wire(), c.profiles.size() > 1);
    REQUIRE(body.IsValid());
    const Measure::GeometryReport deep =
        Measure::CheckGeometry(body, {.deep = true});
    REQUIRE(deep.deep);
    REQUIRE(deep.deep->checked);
    if (x)
      INFO(sweepcheck::Sentence(*x, "sweep"));
    CHECK(x.has_value() == !deep.valid);
  }
}

// The same refusals through the features, with their numbers. A bent path
// rounds a corner on a 5 mm radius: a profile 11 mm wide toward the bend's
// centre reaches 5.5 mm into it and folds; one 16 mm wide across the bend
// (and 1 mm toward it) passes, which a bounding radius would refuse.
TEST_CASE("A sweep that folds round a bend is refused, a flat one passes",
          "[sweep][curve3d]") {
  for (const bool across : {false, true}) {
    INFO((across ? "across" : "into") << " the bend");
    Document doc;
    auto cv = std::make_unique<CurveFeature>("Rail", Curve3DKind::BentPath);
    cv->points = {{0, 0, 0}, {0, 0, 20}, {20, 0, 20}};
    cv->radius = 5.0;
    doc.AddFeature(std::move(cv));
    const uint64_t path = doc.GetFeature(0)->GetId();
    // On XY at the origin, X toward the bend's centre (+X).
    const double w = across ? 1.0 : 11.0, h = across ? 16.0 : 1.0;
    const uint64_t prof = AddSketch(
        doc, SketchPlane(glm::vec3(0), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)),
        "Strip",
        {sketch::Line{{-w / 2, -h / 2}, {w / 2, -h / 2}},
         sketch::Line{{w / 2, -h / 2}, {w / 2, h / 2}},
         sketch::Line{{w / 2, h / 2}, {-w / 2, h / 2}},
         sketch::Line{{-w / 2, h / 2}, {-w / 2, -h / 2}}});
    auto sw = std::make_unique<SweepFeature>("Bar", prof, path);
    SweepFeature* sweep = sw.get();
    doc.AddFeature(std::move(sw));
    if (across) {
      REQUIRE(doc.Regenerate());
      REQUIRE(doc.GetBodies().size() == 1);
      CHECK(Measure::CheckGeometry(doc.GetBodies()[0].shape, {.deep = true})
                .valid);
    } else {
      CHECK_FALSE(doc.Regenerate());
      const std::string why = sweep->GetError();
      CHECK_THAT(why, ContainsSubstring("sweep runs into itself"));
      CHECK_THAT(why, ContainsSubstring("bends on a 5 mm radius"));
      CHECK_THAT(why, ContainsSubstring("reaches 5.5 mm toward the bend's"));
      CHECK(doc.GetBodies().empty());
    }
  }
}

// Circles lofted along a helix of pitch 5: two of radius 2 clear the next
// turn, two of radius 3.5 run into it.
TEST_CASE("A loft along a helix whose turns would meet is refused",
          "[sweep][loft][curve3d]") {
  for (const double r : {2.0, 3.5}) {
    INFO("radius " << r);
    Document doc;
    auto cv = std::make_unique<CurveFeature>("Coil", Curve3DKind::Helix);
    cv->radius = 10.0;
    cv->pitch = 5.0;
    cv->turns = 3.0;
    doc.AddFeature(std::move(cv));
    const uint64_t path = doc.GetFeature(0)->GetId();
    // The helix starts at (10, 0, 0) and, after whole turns, ends at
    // (10, 0, 15), its tangent the same at both.
    const glm::vec3 tangent =
        glm::normalize(glm::vec3(0, 2.0 * M_PI * 10.0, 5.0));
    const uint64_t a = AddSketch(
        doc, SketchPlane(glm::vec3(10, 0, 0), tangent, glm::vec3(1, 0, 0)),
        "Start", {sketch::Circle{{0, 0}, r}});
    const uint64_t b = AddSketch(
        doc, SketchPlane(glm::vec3(10, 0, 15), tangent, glm::vec3(1, 0, 0)),
        "End", {sketch::Circle{{0, 0}, r}});
    auto loft =
        std::make_unique<LoftFeature>("Coil", std::vector<uint64_t>{a, b});
    loft->pathId = path;
    LoftFeature* lf = loft.get();
    doc.AddFeature(std::move(loft));
    if (r < 2.5) {
      REQUIRE(doc.Regenerate());
      REQUIRE(doc.GetBodies().size() == 1);
    } else {
      CHECK_FALSE(doc.Regenerate());
      CHECK_THAT(lf->GetError(), ContainsSubstring("loft runs into itself"));
      CHECK_THAT(lf->GetError(), ContainsSubstring("passes through the body"));
    }
  }
}
