// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What the OpenCASCADE patches fix (nix/patches/, nix/patches/upstream/),
// through our own calls on the bodies that found them, and what a fault the
// signal scope still catches does to the document
// (docs/modeling/README.md#a-caught-kernel-fault).
//
// A patch's test skips where the kernel does not carry it: CI's stock Ubuntu
// jobs link apt's OpenCASCADE, where the fuzz/30 fillet never returns. The
// list comes from the install (cad/OccPatches.h).

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "CostCheck.h"
#include "TestPaths.h"
#include "cad/CADKernel.h"
#include "cad/OccPatches.h"
#include "cad/OccSignals.h"
#include "core/BodyMode.h"
#include "core/DirectEdit.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/Feature.h"
#include "core/features/DraftFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/ShellFeature.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepLib_CheckCurveOnSurface.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Hyperbola.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Precision.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Type.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace {

bool Patched(const char* name) { return occpatch::Carries(name); }

// This thread's CPU seconds: the clock directedit::MakeDeadline counts.
// Elsewhere the process's, which is the same for a single-threaded builder.
double ThreadCpuSeconds() {
#if defined(__linux__) || defined(__APPLE__)
  timespec ts{};
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
    return static_cast<double>(ts.tv_sec) + ts.tv_nsec / 1e9;
#endif
  return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
}

#define REQUIRE_PATCH(name)                                                    \
  do {                                                                         \
    if (!Patched(name))                                                        \
      SKIP("this OpenCASCADE does not carry nix/patches/" name ".patch");      \
  } while (false)

// A body read from tests/fixtures/occ/, named as a primitive is: faces and
// edges in the explorer's and MapShapes' order, the ElementMap convention.
Body Fixture(const char* file) {
  TopoDS_Shape shape;
  BRep_Builder b;
  REQUIRE(
      BRepTools::Read(shape,
                      (fs::path(TestSourceDir()) / "tests/fixtures/occ" / file)
                          .string()
                          .c_str(),
                      b));
  Body body;
  body.name = "Body";
  body.createdBy = 1;
  body.shape = CADShape(shape);
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  return body;
}

[[gnu::noinline]] void NullWrite() {
  volatile int* volatile p = nullptr;
  *p = 1; // NOLINT: the point
}

// A feature whose kernel call faults: the fault caught by the signal scope,
// as a draft builder's SIGSEGV was. A Box underneath, so the document can
// hash and copy it as one.
class FaultingFeature : public BoxFeature {
public:
  FaultingFeature() : BoxFeature("Faults", glm::dvec3(0.0), 1, 1, 1) {}
  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<FaultingFeature>(*this);
  }
  bool Execute(RegenContext& ctx) override {
    (void)ctx;
    if (const auto why = occsig::RunCatchingOccSignals([] { NullWrite(); })) {
      SetError("failed inside OpenCASCADE (" + *why + ")");
      return false;
    }
    return true;
  }
};

} // namespace

// Random design 30's body, a Fillet r0.125 of the edge of a bore beside its
// seam: BRepFilletAPI_MakeFillet::Add never returned (ReorderFaces walked
// round the vertex for ever). ctest gives this case a timeout.
TEST_CASE("The fuzz/30 fillet is refused instead of never returning",
          "[occ][fillet]") {
  REQUIRE_PATCH("occt-fillet-reorder-faces-loop");
  const Body body = Fixture("fillet-reorder-faces-loop.brep");
  for (const EdgeBlendOp op : {EdgeBlendOp::Fillet, EdgeBlendOp::Chamfer}) {
    ElementMap map;
    std::string error;
    const CADShape out = topo::EdgeBlendNamed(body.shape, body.elementMap, {50},
                                              op, 0.125, 9, map, &error);
    CHECK_FALSE(out.IsValid());
    CHECK_THAT(error, ContainsSubstring("tangent chain"));
  }
  // And refused before it is committed: the edges are only added.
  const std::vector<Body> bodies{body};
  const Document doc;
  const FilletFeature fillet("Round", {{1, *body.elementMap.EdgeNameOf(50)}},
                             0.125);
  CHECK_THAT(fillet.WhyRefusedOn(bodies, doc),
             ContainsSubstring("tangent chain"));
}

namespace {
// The Draft the action matrix made: `faces` (explorer indices) of the body,
// 2 degrees about the world plane `neutral` at the body's low side.
std::string DraftError(Body body, const std::vector<int>& faces,
                       PlaneType neutral) {
  std::vector<ElementRef> refs;
  for (int f : faces)
    refs.push_back({1, *body.elementMap.NameOf(f)});
  std::vector<Body> bodies{body};
  std::vector<std::unique_ptr<Feature>> none;
  DraftFeature draft("Draft", 1, refs, 2.0, neutral);
  RegenContext ctx{bodies, none, 0};
  CHECK_FALSE(draft.Execute(ctx));
  return draft.GetError();
}
} // namespace

TEST_CASE("A draft past a sphere's pole fails without a fault",
          "[occ][draft]") {
  // reference/38-subtract-sphere: Draft_Modification::Perform dereferenced
  // the 3D curve of the pole's degenerated edge, which has none.
  REQUIRE_PATCH("occt-draft-null-curve-and-parallel");
  const unsigned faults = occsig::FaultCount();
  const std::string why =
      DraftError(Fixture("draft-null-curve.brep"), {1, 2, 3, 4}, PlaneType::XZ);
  CHECK_THAT(why, ContainsSubstring("draft failed"));
  CHECK_THAT(why, !ContainsSubstring("OSD_"));
  CHECK(occsig::FaultCount() == faults);
}

TEST_CASE("A draft whose edge runs parallel to a face fails without throwing",
          "[occ][draft]") {
  // reference/37-union: an Extrema_ExtCS that found the curve parallel had
  // a distance and no points, and Perform read the first point.
  REQUIRE_PATCH("occt-draft-null-curve-and-parallel");
  const Body body = Fixture("draft-parallel-extrema.brep");
  // The feature refuses it before the builder now: face 3 goes on, on its
  // own plane, into face 8, which it does not draft
  // (docs/modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid).
  const std::string why = DraftError(body, {0, 3, 4, 5}, PlaneType::YZ);
  CHECK_THAT(why, ContainsSubstring("into face '1/face8'"));
  // The builder asked the same answers without reading the absent point.
  const TopoDS_Shape shape =
      BRepBuilderAPI_Copy(body.shape.GetShape(), false, false).Shape();
  glm::dvec3 lo, hi;
  body.shape.GetBoundingBox(lo, hi);
  const gp_Pln neutral(gp_Pnt(lo.x, 0, 0), gp_Dir(1, 0, 0));
  std::string threw;
  try {
    BRepOffsetAPI_DraftAngle draft(shape);
    int k = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), k++)
      if (k == 0 || (k >= 3 && k <= 5))
        draft.Add(TopoDS::Face(ex.Current()), gp_Dir(1, 0, 0),
                  2.0 * M_PI / 180.0, neutral);
    draft.Build();
  } catch (const Standard_Failure& e) {
    threw = e.DynamicType()->Name();
  }
  CHECK(threw != "Standard_OutOfRange");
}

TEST_CASE("The modelled thread's end-cap fillet fails without a fault",
          "[occ][fillet]") {
  // reference/25-modelled-thread: TopOpeBRepBuild's CorrectUnclosedWire
  // removed edges from the wire it was iterating.
  REQUIRE_PATCH("occt-topopebrep-unclosed-wire-iterator");
  const unsigned faults = occsig::FaultCount();
  Body body = Fixture("fillet-unclosed-wire.brep");
  const std::string edge = *body.elementMap.EdgeNameOf(13);
  std::vector<Body> bodies{body};
  std::vector<std::unique_ptr<Feature>> none;
  FilletFeature fillet("Round", {{1, edge}}, 0.184391);
  RegenContext ctx{bodies, none, 0};
  CHECK_FALSE(fillet.Execute(ctx));
  CHECK_THAT(fillet.GetError(), !ContainsSubstring("OSD_"));
  CHECK(occsig::FaultCount() == faults);
}

// generator/toolmakers_clamp's M3 retaining screw (action_matrix_full_3):
// BRepOffset_MakeOffset::BuildOffsetByArc registered its offset faces in the
// order of a map hashed on shape address, so the same shell came back valid
// on one copy and invalid on the next, and the valid ones differed in their
// volume's last digits (upstream's OCCT#1600). Every face of the screw,
// opened by the action matrix's wall, on copies at new addresses with a
// different amount of heap held before each: one answer per face.
TEST_CASE("A shell of the clamp's screw answers alike on every copy",
          "[occ][shell][determinism][slow]") {
  REQUIRE_PATCH("occt-offset-arc-bind-order");
  const Body base = Fixture("shell-arc-bind-order.brep");
  const TopoDS_Shape& shape = base.shape.GetShape();
  int faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    faces++;
  REQUIRE(faces > 0);
  std::vector<std::unique_ptr<Feature>> none;
  std::vector<std::vector<char>> held;
  for (int face = 0; face < faces; face++) {
    const std::string name = *base.elementMap.NameOf(face);
    std::set<std::string> answers;
    for (int copy = 0; copy < 24; copy++) {
      held.emplace_back(64 * (copy * 7 % 13 + 1));
      std::vector<Body> bodies{base};
      bodies[0].shape = CADShape(BRepBuilderAPI_Copy(shape, false).Shape());
      ShellFeature shell("Sh", 1, {ElementRef{1, name}}, 0.05);
      RegenContext ctx{bodies, none, 0};
      if (shell.Execute(ctx)) {
        char volume[64];
        std::snprintf(volume, sizeof volume, "built, %.17g mm3",
                      bodies[0].shape.Volume());
        answers.insert(volume);
      } else {
        // What follows the semicolon is the search for a wall that does
        // fit, which has a wall-clock share of the draw's time and says so
        // when it runs out: on a loaded machine, not an answer of the kernel.
        const std::string why = shell.GetError();
        answers.insert("refused: " + why.substr(0, why.find(';')));
      }
    }
    std::string seen;
    for (const std::string& a : answers)
      seen += "\n  " + a;
    INFO("face " << face << " (" << name << "):" << seen);
    CHECK(answers.size() == 1);
  }
}

// golden/v146-worm, a Shell of 0.02 mm (the Shell tool's default, a tenth
// of its thinnest wall) opening its face 1: from about 3 s in, one edge/face
// intersection of two neighbouring offset faces ran for one to three minutes
// without asking the progress indicator, so the Shell's budget was overrun
// by as much (nix/patches/upstream/offset-inter3d-progress.md). A deadline
// inside that stretch is now heard there: the longest silence measured is
// about 1 s, under load. Unpatched, a 15 s deadline returned after 170 to
// 270 s.
TEST_CASE("A thin shell of the worm stops when its deadline passes",
          "[occ][shell][slow]") {
  REQUIRE_PATCH("occt-offset-inter3d-progress");
  const Body worm = Fixture("shell-worm-thin-wall.brep");
  TopTools_ListOfShape open;
  int k = 0;
  for (TopExp_Explorer ex(worm.shape.GetShape(), TopAbs_FACE); ex.More();
       ex.Next(), k++)
    if (k == 1)
      open.Append(ex.Current());
  REQUIRE(open.Extent() == 1);
  // Inside the silent stretch on any machine this runs on: it starts within
  // a few seconds and lasts most of a minute even on a quiet one.
  const double deadline = 15.0;
  const Handle(Message_ProgressIndicator) stop =
      directedit::MakeDeadline(deadline);
  // Timed on the deadline's own clock, this thread's CPU: on the wall a
  // loaded machine stretches the 15 CPU seconds before it expires too, and
  // a contended run read 24 s "late" that had stopped on time.
  const double t0 = ThreadCpuSeconds();
  BRepOffsetAPI_MakeThickSolid maker;
  maker.MakeThickSolidByJoin(worm.shape.GetShape(), open, -0.02, 2.0e-4,
                             BRepOffset_Skin, false, false, GeomAbs_Arc, false,
                             stop->Start());
  const double took = ThreadCpuSeconds() - t0;
  CHECK(directedit::Expired(stop));
  CHECK_FALSE(maker.IsDone());
  INFO("stopped " << took - deadline << " CPU s after its deadline");
  // Ten times the longest silence measured, and a tenth of what an unheard
  // deadline overran by.
  NOT_A_COST_CHECK("a hang guard: the deadline is the kernel's own clock");
  CHECK(took < deadline + 10.0);
}

// The v217 golden's pad after the reader fuzz's damage to its sketch
// (part-dir/v217-closed-spline-two-edges/features/1-sketch.json:drop_run:2,
// a pole thrown far out): a 0.5 mm fillet of its top outline spent minutes
// in one ChFi3d_Builder::StoreData, probing ever closer to the blend's start
// for a non-degenerate normal (nix/patches/upstream/fillet-orientation-
// probe.md). Now a failed fillet, at once.
TEST_CASE("A fillet whose blend normal stays degenerate fails at once",
          "[occ][fillet]") {
  REQUIRE_PATCH("occt-fillet-orientation-probe");
  const Body pad = Fixture("fillet-orientation-probe.brep");
  // The top cap's outline: the two halves of the spline at z = 4.
  std::vector<int> top;
  int k = 0;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(pad.shape.GetShape(), TopAbs_EDGE, edges);
  for (k = 1; k <= edges.Extent(); k++) {
    double a = 0.0, b = 0.0;
    const TopoDS_Edge& e = TopoDS::Edge(edges(k));
    const Handle(Geom_Curve) c = BRep_Tool::Curve(e, a, b);
    if (c.IsNull())
      continue;
    if (std::abs(c->Value(a).Z() - 4.0) < 1e-6 &&
        std::abs(c->Value(0.5 * (a + b)).Z() - 4.0) < 1e-6)
      top.push_back(k - 1);
  }
  REQUIRE(top.size() == 2);
  ElementMap map;
  std::string error;
  // A cost, on this thread's CPU: unpatched it ran past ctest's minute.
  const double t0 = ThreadCpuSeconds();
  const CADShape out = topo::EdgeBlendNamed(
      pad.shape, pad.elementMap, top, EdgeBlendOp::Fillet, 0.5, 9, map, &error);
  const double took = ThreadCpuSeconds() - t0;
  CHECK_FALSE(out.IsValid());
  CHECK_FALSE(error.empty());
  INFO(error);
  CHECK_COST(took < 10.0);
}

// Random design 17's body, a 0.002 mm shell opening its blend face (face 9):
// the arc join's intersection of two offset faces failed, and
// BRepOffset_Tool::Inter3D read the failed pave filler's section blocks,
// which have no edge, and faulted at address 0. It now throws.
TEST_CASE("A thin shell whose offset faces do not intersect fails without a "
          "fault",
          "[occ][shell]") {
  REQUIRE_PATCH("occt-offset-inter3d-progress");
  const Body body = Fixture("shell-inter3d-failed.brep");
  TopTools_ListOfShape open;
  int k = 0;
  for (TopExp_Explorer ex(body.shape.GetShape(), TopAbs_FACE); ex.More();
       ex.Next(), k++)
    if (k == 9)
      open.Append(ex.Current());
  REQUIRE(open.Extent() == 1);
  const unsigned faults = occsig::FaultCount();
  BRepOffsetAPI_MakeThickSolid maker;
  const auto why = occsig::RunCatchingOccSignals([&] {
    maker.MakeThickSolidByJoin(body.shape.GetShape(), open, -0.002, 2.0e-5,
                               BRepOffset_Skin, false, false, GeomAbs_Arc,
                               false);
  });
  REQUIRE(why);
  CHECK_THAT(*why, ContainsSubstring("Inter3D"));
  CHECK(occsig::FaultCount() == faults);
}

TEST_CASE("A caught kernel fault leaves the earlier bodies as they were and "
          "drops the regen cache",
          "[occ][regen]") {
  Document doc;
  doc.AddFeature(
      std::make_unique<BoxFeature>("Box", glm::dvec3(0.0), 40, 30, 20));
  const auto snapshot = [&] {
    const Body& b = doc.GetBodies().front();
    glm::dvec3 lo, hi;
    b.shape.GetBoundingBox(lo, hi, true);
    std::vector<double> t;
    for (TopExp_Explorer ex(b.shape.GetShape(), TopAbs_EDGE); ex.More();
         ex.Next())
      t.push_back(BRep_Tool::Tolerance(TopoDS::Edge(ex.Current())));
    return std::make_tuple(b.shape.Volume(), lo, hi, t);
  };
  const auto before = snapshot();
  REQUIRE(doc.RegenCacheSize() > 0);
  const unsigned faults = occsig::FaultCount();
  doc.AddFeature(std::make_unique<FaultingFeature>());
  const Feature* f = doc.GetFeature(1);
  CHECK(occsig::FaultCount() == faults + 1);
  CHECK_THAT(f->GetError(), ContainsSubstring("OSD_SIGSEGV"));
  CHECK(doc.KernelFaulted(f->GetId()));
  // Nothing from before the fault is served from the cache again.
  CHECK(doc.CachedBodiesAfter(0) == nullptr);
  doc.RemoveFeature(1); // what undo does
  CHECK(snapshot() == before);
}

// occt-error-handler-thread-local.patch: every OCC_CATCH_SIGNALS scope
// links a Standard_ErrorHandler into a stack, and OCCT 7.9 keeps ONE stack
// for every thread, behind one mutex. A boolean opens thousands of scopes
// (two per function evaluation of its curve-on-surface tolerance check), so
// query booleans on 22 threads spent more time queued in the kernel's futex
// than computing: the strandbeest's leg-pair study took 148 s wall and
// 1468 s of system time on 22 threads, 85 s on 8.
//
// COST (CPU time; docs/ui/testing.md#tests-that-time-things): a scope's CPU
// on every core at once against its CPU on one. Per thread the stack is the
// thread's own, so the two are alike; behind the one mutex each scope pays
// for the queue: 13 us of CPU a scope on 22 threads against 37 ns on one
// unpatched, 17 ns against 11 ns patched. The bound leaves room for the
// E-cores: a hybrid CPU's low-power core spends about 3.3 times a P-core's
// CPU on the same work, and all threads land on both kinds where one lands
// on either. Load only lowers the contention it measures, so a busy machine
// can pass the unpatched kernel, never fail the patched one.
TEST_CASE("Signal scopes on every thread cost what one thread's do", "[occ]") {
  REQUIRE_PATCH("occt-error-handler-thread-local");
  const unsigned threads = std::max(2u, std::thread::hardware_concurrency());
  constexpr long kScopes = 400000;
  const auto scopes = [] {
    for (long i = 0; i < kScopes; ++i) {
      Standard_ErrorHandler handler; // what OCC_CATCH_SIGNALS declares
      (void)handler;
    }
  };
  const auto cpuPerScope = [&](unsigned n) {
    const std::clock_t t0 = std::clock();
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < n; ++t)
      pool.emplace_back(scopes);
    for (std::thread& th : pool)
      th.join();
    return double(std::clock() - t0) / CLOCKS_PER_SEC / double(n * kScopes);
  };
  const double one = cpuPerScope(1);
  const double all = cpuPerScope(threads);
  INFO(threads << " threads: " << 1e9 * all << " ns of CPU a scope, against "
               << 1e9 * one << " ns on one");
  CHECK_COST(all < 8.0 * one);
}

namespace {

// A thread's flank as a vendor's surfaces export writes it: a ruled
// B-spline between two helices (degree 1 x 2, `spans` knot spans along),
// each long side split into `perSide` edges whose 3D curves bow `bowMm` past
// the boundary iso they follow, the p-curves left out. Written to a STEP.
std::string WriteFlankStep(int spans, int perSide, double bowMm) {
  const auto helix = [](double r, double t) { // 5 turns, pitch 1.5
    const double a = t * 5.0 * 2.0 * M_PI;
    return gp_Pnt(r * std::cos(a), r * std::sin(a), t * 7.5 + (r - 10.0) * 0.4);
  };
  const int nv = spans + 2;
  TColgp_Array2OfPnt poles(1, 2, 1, nv);
  for (int j = 1; j <= nv; j++) {
    const double t = j == 1 ? 0.0 : (j == nv ? 1.0 : (j - 1.5) / spans);
    poles(1, j) = helix(10.0, t);
    poles(2, j) = helix(12.0, t);
  }
  TColStd_Array1OfReal uKnots(1, 2), vKnots(1, spans + 1);
  TColStd_Array1OfInteger uMults(1, 2), vMults(1, spans + 1);
  uKnots(1) = 0.0;
  uKnots(2) = 1.0;
  uMults(1) = uMults(2) = 2;
  for (int i = 1; i <= spans + 1; i++) {
    vKnots(i) = double(i - 1) / spans;
    vMults(i) = (i == 1 || i == spans + 1) ? 3 : 1;
  }
  const Handle(Geom_BSplineSurface) flank =
      new Geom_BSplineSurface(poles, uKnots, vKnots, uMults, vMults, 1, 2);
  // the side U = u from v0 to v1, bowed outward (-dS/du at U = 0)
  const auto side = [&](double u, double outward, double v0, double v1) {
    constexpr int kPoints = 41;
    TColgp_Array1OfPnt pts(1, kPoints);
    for (int i = 1; i <= kPoints; i++) {
      const double s = double(i - 1) / (kPoints - 1);
      gp_Pnt p;
      gp_Vec du, dv;
      flank->D1(u, v0 + (v1 - v0) * s, p, du, dv);
      pts(i) = p.Translated(du.Normalized() *
                            (outward * bowMm * std::sin(M_PI * s)));
    }
    return GeomAPI_PointsToBSpline(pts, 3, 8, GeomAbs_C2, 1e-7).Curve();
  };
  BRep_Builder b;
  TopoDS_Wire wire;
  b.MakeWire(wire);
  std::vector<TopoDS_Vertex> at0, at1;
  for (int k = 0; k <= perSide; k++) {
    at0.push_back(
        BRepBuilderAPI_MakeVertex(flank->Value(0, double(k) / perSide)));
    at1.push_back(
        BRepBuilderAPI_MakeVertex(flank->Value(1, double(k) / perSide)));
  }
  for (int k = 0; k < perSide; k++)
    b.Add(wire, BRepBuilderAPI_MakeEdge(
                    side(0, -1, double(k) / perSide, double(k + 1) / perSide),
                    at0[k], at0[k + 1]));
  b.Add(wire, BRepBuilderAPI_MakeEdge(at0[perSide], at1[perSide]));
  for (int k = perSide; k > 0; k--)
    b.Add(wire, BRepBuilderAPI_MakeEdge(
                    side(1, 1, double(k) / perSide, double(k - 1) / perSide),
                    at1[k], at1[k - 1]));
  b.Add(wire, BRepBuilderAPI_MakeEdge(at1[0], at0[0]));
  TopoDS_Face face;
  b.MakeFace(face, flank, 1e-7);
  b.Add(face, wire);
  const std::string path =
      (fs::temp_directory_path() / "lobole-thread-flank.step").string();
  STEPControl_Writer writer; // the edges carry no p-curve to write
  writer.Transfer(face, STEPControl_AsIs);
  REQUIRE(writer.Write(path.c_str()) == IFSelect_RetDone);
  return path;
}

} // namespace

// occt-pcurve-bounded-newton.patch: a STEP's read-time repair computes the
// p-curves a writer left out by projecting each edge onto its face point by
// point, each point from the last (ShapeAnalysis_Surface::NextValueOfUV).
// That Newton gave up as soon as an iterate left the surface's parameter
// range, which is where the nearest point of a point a little past the
// boundary lies, so every point of an edge drawn just outside its face went
// to the global search, a grid over every knot span: 399 CPU-s for one
// face of Öhlins' damper, 2 x 607 knots. The flank here is that face in
// small: 300 spans, 20 edges bowing 2e-4 mm out. Unpatched its read costs
// about 10 s of CPU (a P-core), patched 0.2 s.
//
// COST (CPU time; docs/ui/testing.md#tests-that-time-things): the read
// against 3 s, which an E-core's 3.3 times the patched cost stays far
// under. The answer is the global search's: each long side's p-curve on
// its boundary iso, and no farther from its 3D curve than the unpatched
// kernel's (1.6e-3 mm here, where the bow and the interpolation of a
// p-curve through 23 points over 30 spans meet).
TEST_CASE("A STEP's p-curves past a B-spline face's boundary are found "
          "locally",
          "[occ][import]") {
  REQUIRE_PATCH("occt-pcurve-bounded-newton");
  const std::string path = WriteFlankStep(300, 10, 2e-4);
  CADKernel::ImportedModel model;
  const std::clock_t t0 = std::clock();
  REQUIRE(CADKernel::Instance().LoadSTEPStructured(path, model));
  const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
  fs::remove(path);
  INFO("the read took " << cpu << " s of CPU");
  CHECK_COST(cpu < 3.0);

  REQUIRE(model.products.size() == 1);
  const TopoDS_Shape shape = model.products[0].shape.GetShape();
  CHECK(BRepCheck_Analyzer(shape).IsValid());
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  REQUIRE(faces.Extent() == 1);
  const TopoDS_Face face = TopoDS::Face(faces(1));
  int edges = 0, onBoundary = 0;
  double worst = 0.0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
    double first = 0.0, last = 0.0;
    const Handle(Geom2d_Curve) pcurve =
        BRep_Tool::CurveOnSurface(edge, face, first, last);
    REQUIRE(!pcurve.IsNull());
    edges++;
    BRepLib_CheckCurveOnSurface check(edge, face);
    check.Perform();
    REQUIRE(check.IsDone());
    worst = std::max(worst, check.MaxDistance());
    // a long side: its p-curve on U = 0 or U = 1 all along
    double offIso = 1.0;
    for (const double iso : {0.0, 1.0}) {
      double off = 0.0;
      for (int i = 0; i <= 20; i++)
        off = std::max(
            off, std::abs(pcurve->Value(first + (last - first) * i / 20.0).X() -
                          iso));
      offIso = std::min(offIso, off);
    }
    if (offIso < 1e-6)
      onBoundary++;
  }
  CHECK(edges == 22);
  CHECK(onBoundary == 20);
  CHECK(worst < 2e-3);
}

namespace {

// A block 40 x 17.5 x 37.5 drilled 10 deep, d 2.5, from its front face: a
// cylinder ending in a 118° drill point, as a Hole is.
TopoDS_Shape DrilledBlock() {
  const double r = 1.25, depth = 10.0;
  const double tip = r / std::tan(59.0 * M_PI / 180.0);
  const TopoDS_Shape box =
      BRepPrimAPI_MakeBox(gp_Pnt(-20, -8.75, 0), 40, 17.5, 37.5).Shape();
  const TopoDS_Shape bore =
      BRepPrimAPI_MakeCylinder(
          gp_Ax2(gp_Pnt(10, -8.75, 18.75), gp_Dir(0, 1, 0)), r, depth)
          .Shape();
  const TopoDS_Shape point =
      BRepPrimAPI_MakeCone(
          gp_Ax2(gp_Pnt(10, -8.75 + depth, 18.75), gp_Dir(0, 1, 0)), r, 0.0,
          tip)
          .Shape();
  return BRepAlgoAPI_Cut(box, BRepAlgoAPI_Fuse(bore, point).Shape()).Shape();
}

} // namespace

// occt-findvalidrange-branch-step.patch: two drill points a micron apart
// meet in a hyperbola whose parameter runs over about 30, and
// BRepLib::FindValidRange walked it from each vertex in steps of a hundredth
// of the vertex's tolerance in parameter, 1e8 steps a call where the curve
// is slow: the exact fuse of the block with its copy moved 1e-6 mm took 24 s
// of CPU unpatched (a minute for random design 3, which has two holes), and
// fails in 0.1 s patched. The fuzzy retry then builds the block.
//
// COST (CPU time; docs/ui/testing.md#tests-that-time-things): the exact fuse
// against 3 s, 30 times the patched cost and an eighth of the unpatched.
TEST_CASE("A body fused with its copy a micron away does not walk the "
          "hyperbola where their drill points meet",
          "[occ][boolean]") {
  REQUIRE_PATCH("occt-findvalidrange-branch-step");
  const TopoDS_Shape block = DrilledBlock();
  gp_Trsf nudge;
  nudge.SetTranslation(gp_Vec(-6.283513814512867e-07, -1.7925765511976e-07,
                              -7.569948708605792e-07));
  const TopoDS_Shape moved = BRepBuilderAPI_Transform(block, nudge, true);

  BRepAlgoAPI_Fuse exact;
  TopTools_ListOfShape args, tools;
  args.Append(block);
  tools.Append(moved);
  exact.SetArguments(args);
  exact.SetTools(tools);
  exact.SetNonDestructive(true);
  const std::clock_t t0 = std::clock();
  exact.Build();
  const double cpu = double(std::clock() - t0) / CLOCKS_PER_SEC;
  INFO("the exact fuse took " << cpu << " s of CPU");
  CHECK_COST(cpu < 3.0);

  // What a body boolean makes of it: the block, to the nudge.
  const CADShape a(block), b(moved);
  const CheckedBoolean both = CheckedBooleanNamed(
      "Self", BooleanOp::Union, "Block", a, ElementMap{}, b, ElementMap{}, 9);
  INFO(both.refusal << both.error);
  REQUIRE(both.shape.IsValid());
  CHECK(both.shape.SolidCount() == 1);
  CHECK(both.shape.Volume() > a.Volume() * (1 - 1e-9));
  GProp_GProps skin;
  BRepGProp::SurfaceProperties(block, skin);
  CHECK(both.shape.Volume() < a.Volume() * (1 + 1e-9) + skin.Mass() * 1e-6);
}

// The range it finds is the one the walk found: on a hyperbola edge whose
// vertices carry a tolerance, each end of the valid range lies on its
// vertex's sphere, and nothing between them inside either sphere.
TEST_CASE("The valid range of a hyperbola edge starts where it leaves its "
          "vertices",
          "[occ][boolean]") {
  REQUIRE_PATCH("occt-findvalidrange-branch-step");
  for (const auto& [major, minor] :
       {std::pair{4e-7, 3e-7}, std::pair{1.0, 1e-6}, std::pair{2.0, 5.0}}) {
    INFO("radii " << major << " " << minor);
    const Handle(Geom_Hyperbola) h = new Geom_Hyperbola(
        gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(0, 0, 1)), major, minor);
    const double first = -15.0, last = 12.0;
    const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(h, first, last);
    TopoDS_Vertex v1, v2;
    TopExp::Vertices(edge, v1, v2);
    const double tol = 2e-4;
    BRep_Builder builder;
    builder.UpdateVertex(v1, tol);
    builder.UpdateVertex(v2, tol);
    double f = 0.0, l = 0.0;
    REQUIRE(BRepLib::FindValidRange(edge, f, l));
    CHECK(f > first);
    CHECK(l < last);
    const gp_Pnt p1 = BRep_Tool::Pnt(v1), p2 = BRep_Tool::Pnt(v2);
    // The tolerance FindValidRange uses, the vertex's plus Confusion; and
    // how far its binary search may leave an end, a parametric Confusion
    // at the curve's speed there (a millimetre and more far out on a
    // hyperbola's arm, which the walk's search left as well).
    const double sphere = tol + Precision::Confusion();
    const auto slack = [&](double u) {
      return Precision::PConfusion() * h->DN(u, 1).Magnitude() + 1e-3 * sphere;
    };
    CHECK(std::abs(h->Value(f).Distance(p1) - sphere) < slack(f));
    CHECK(std::abs(h->Value(l).Distance(p2) - sphere) < slack(l));
    int inside = 0;
    for (int i = 1; i < 1000; i++) {
      const gp_Pnt p = h->Value(f + (l - f) * i / 1000.0);
      inside += p.Distance(p1) < sphere - slack(f) ||
                p.Distance(p2) < sphere - slack(l);
    }
    CHECK(inside == 0);
  }
}
