// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Headless unit tests for the ui/ actions layer.
//
// THE PATTERN THIS FILE ESTABLISHES
// ---------------------------------
// The actions layer (AppActions / AssemblyActions / SimulationActions) is
// ~3,800 lines of document logic that happens to live under src/ui/. Until
// now it could only be reached through the ImGui test engine, so pinning a
// piece of arithmetic — where a split's knife lands, what a camera should
// frame — cost a GPU, an Xvfb display and a place in the 80-second GUI suite.
//
// It needs NO renderer stub and no abstract interface. Every renderer pointer
// in AppState is already null-checked, because --headless runs the whole
// application that way. So a test constructs an AppState, leaves those
// pointers null, and calls the real function: the sync paths no-op exactly as
// they do headless, and the logic under test runs for real against a real
// OpenCASCADE body.
//
//   ui::AppState state;
//   state.document = std::make_unique<Document>();
//   state.commands = std::make_unique<CommandStack>();
//   ui::EnsureParts(state);          // renderers stay null
//
// What belongs here: geometry and document logic — derived defaults, bounds,
// BOM totals, explode offsets, undo/redo semantics. What does NOT: anything
// about widgets. designer_tests links ImGui as a side effect of linking
// designer_app, so calling an ImGui function without a context CRASHES rather
// than failing to compile. Click paths stay in the GUI suite, where they are
// the actual subject.
//
// See docs/architecture.md#the-ui-actions-layer.

#include "core/cam/CamToolpath.h"
#include "core/features/ImportFeature.h"
#include "core/fem/SimDocument.h"
#include "remote/RemoteAssembly.h"
#include "render/Camera.h"
#include "study_fixtures.h"
#include "ui/BackgroundJobs.h"
#include "ui/BodyMeasures.h"
#include "ui/CreateActions.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h"
#include "ui/DrawingJob.h"
#include "ui/PrimitiveTool.h" // SnapPrimitiveAxis
#include "ui/ProjectActions.h"
#include "ui/SceneOverlays.h"
#include "ui/SimRunActions.h"
#include "ui/SimTree.h"
#include "ui/SketchInteraction.h" // WorldToScreen
#include "ui/StudyPanel.h"        // SimulationLoadLabel
#include "ui/VariableActions.h"   // GlobalUndo, GlobalRedo
#include "ui/ViewActions.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <set>

#include "MemoryRefusal.h"
#include "cad/CADKernel.h"
#include "cad/Integrate.h"
#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/PartMeasures.h"
#include "core/PartSource.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/BaseFlangeFeature.h"
#include "core/features/BooleanFeature.h"
#include "core/features/EdgeFlangeFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/SplitFeature.h"
#include "core/fem/FemStudy.h"
#include "core/io/GitVault.h"
#include "core/io/Serialization.h"
#include "core/parts/FastenerTable.h"
#include "remote/RemoteContact.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/CamJobs.h"
#include "ui/CamPanel.h"
#include "ui/CamTool.h"
#include "ui/FeatureTreePanel.h"
#include "ui/FileDialogs.h"
#include "ui/ImportJob.h"
#include "ui/JobActions.h"
#include "ui/Overlays.h"
#include "ui/PatternMateActions.h"
#include "ui/RouteActions.h"
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // UpdateSketchStatus
#include "ui/SyncJob.h"
#include "ui/TerminalPanel.h"
#include <cstdlib>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <Bnd_Box.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>

#include <atomic>
#include <cfloat>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <thread>
#include <unistd.h>

using Catch::Matchers::WithinAbs;

namespace {

// An AppState shaped exactly like the headless one: a document, a command
// stack, and every renderer/selector pointer left null.
ui::AppState MakeHeadlessState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  REQUIRE(state.meshRenderer == nullptr);
  REQUIRE(state.outlineRenderer == nullptr);
  REQUIRE(state.faceSelector == nullptr);
  return state;
}

// A box whose min corner is `at`, so "the body is not at the origin" — the
// case a default derived from a literal gets wrong.
//
// Returns the id AFTER the add: Document::AddFeature is what assigns the
// stable id, so a Feature's GetId() is still 0 while it is being built. That
// id is what Body::createdBy carries and what a Split's bodyId references.
uint64_t AddBox(Document& doc, const glm::vec3& at, double w, double h,
                double d) {
  doc.AddFeature(std::make_unique<BoxFeature>("Box", at, w, h, d));
  return doc.GetFeature(doc.FeatureCount() - 1)->GetId();
}

} // namespace

// ---------------------------------------------------------------------------
// RecenterSplitOffset — the derived-defaults rule, in arithmetic
//
// CLAUDE.md: "A default carrying a unit — mm, degrees, a scale, a position —
// must be derived from what it acts on, never a literal." Split is the tool
// where that is easiest to get wrong and hardest to see: an offset is measured
// FROM THE CHOSEN PLANE, so a value that cuts the body through one plane is a
// knife in mid-air on the next. A silent miss regenerates as "fewer than two
// solids" — a red feature, with nothing saying the number was the problem.
//
// The dogfooding round found exactly this ("a split plane at the origin
// missing the body"). Nothing tested it until now.
// ---------------------------------------------------------------------------

// The GPU topology solver is wired in where the run starts. The define lived
// on the `designer` executable while SimulationActions.cpp was compiled into
// designer_app, so from the day the library split off every topology run
// went to the CPU -- 4 minutes an iteration on the pan/tilt yoke -- and
// study_status said "cpu (Eigen CG-IC)" with no reason.
TEST_CASE("a build with the GPU topology solver starts runs with it",
          "[actions][topopt]") {
#ifdef LOBOLE_EXPECT_TOPO_GPU
  CHECK(ui::TopologyGpuBuiltIn());
#else
  CHECK_FALSE(ui::TopologyGpuBuiltIn());
#endif
}

TEST_CASE("a split's offset is derived from the body, not a literal",
          "[actions][defaults]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;

  // A body sitting well off the origin, 20 tall, spanning y in [30, 50].
  const uint64_t boxId = AddBox(doc, glm::vec3(5.0f, 30.0f, -8.0f), 10, 20, 6);
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);

  SplitFeature split("Split", boxId);
  split.basePlane = PlaneType::XZ; // normal +Y, origin at 0
  ui::RecenterSplitOffset(state, split);

  // Mid-body along +Y is y = 40. A literal default (0, or 1.0) would put the
  // knife 30-40 units below the body and the split would find nothing to cut.
  CHECK_THAT(split.offset, WithinAbs(40.0, 1e-6));
}

TEST_CASE("a split re-centres when its plane changes", "[actions][defaults]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  // Deliberately different extents per axis, so an axis mix-up cannot hide.
  const uint64_t boxId = AddBox(doc, glm::vec3(2.0f, 30.0f, -8.0f), 10, 20, 6);
  doc.Regenerate();

  SplitFeature split("Split", boxId);
  split.basePlane = PlaneType::XZ; // +Y: mid-body at 40
  ui::RecenterSplitOffset(state, split);
  CHECK_THAT(split.offset, WithinAbs(40.0, 1e-6));

  // Switching the plane must re-derive, not keep the old number: 40 measured
  // along +Z is nowhere near this body (z spans [-8, -2]).
  split.basePlane = PlaneType::XY; // +Z: mid-body at -5
  ui::RecenterSplitOffset(state, split);
  CHECK_THAT(split.offset, WithinAbs(-5.0, 1e-6));

  split.basePlane = PlaneType::YZ; // +X: mid-body at 7
  ui::RecenterSplitOffset(state, split);
  CHECK_THAT(split.offset, WithinAbs(7.0, 1e-6));
}

TEST_CASE("re-centring never overwrites a user's expression",
          "[actions][defaults]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  const uint64_t boxId = AddBox(doc, glm::vec3(0.0f, 30.0f, 0.0f), 10, 20, 6);
  doc.Regenerate();

  SplitFeature split("Split", boxId);
  split.basePlane = PlaneType::XZ;
  split.offset = 3.0;
  split.offset.expr = "plate_t / 2"; // the user drove it

  ui::RecenterSplitOffset(state, split);

  // An expression is the user's statement of intent. Re-deriving over it would
  // silently break the parametric link — the value AND the expression must
  // both survive.
  CHECK_THAT(split.offset, WithinAbs(3.0, 1e-9));
  CHECK(split.offset.expr == "plate_t / 2");
}

TEST_CASE("re-centring finds the body before AND after the split runs",
          "[actions][defaults]") {
  // The subtle branch. Before the split executes, the source body is present
  // and stamped with the box's id. After a SUCCESSFUL split the source is
  // GONE, replaced by pieces stamped with the split's own id. Matching only
  // the source id would make a plane change on a working split find nothing
  // and silently leave a stale offset behind.
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  const uint64_t boxId = AddBox(doc, glm::vec3(0.0f, 30.0f, 0.0f), 10, 20, 6);
  doc.Regenerate();

  auto owned = std::make_unique<SplitFeature>("Split", boxId);
  SplitFeature* split = owned.get();
  split->basePlane = PlaneType::XZ;
  ui::RecenterSplitOffset(state, *split); // pre-execute: source body present
  const double before = split->offset;
  CHECK_THAT(before, WithinAbs(40.0, 1e-6));

  doc.AddFeature(std::move(owned));
  doc.Regenerate();
  REQUIRE(split->GetError().empty()); // the derived offset actually cut
  REQUIRE(doc.GetBodies().size() == 2);
  for (const Body& b : doc.GetBodies())
    REQUIRE(b.createdBy == split->GetId()); // source replaced by the pieces

  // Now CHANGE the plane. This is the assertion that has teeth: a lookup that
  // only matches the source id finds nothing post-split, leaves the offset
  // untouched, and the stale 40 survives. Asserting "unchanged on the same
  // plane" would pass against exactly that bug — it did, until sabotage said
  // so — because doing nothing and re-deriving the same number look alike.
  split->basePlane = PlaneType::XY; // +Z: the pieces span z [0, 6], mid at 3
  ui::RecenterSplitOffset(state, *split);
  CHECK_THAT(split->offset, WithinAbs(3.0, 1e-6));
  CHECK(split->offset != before); // and it is not the stale value
}

// ---------------------------------------------------------------------------
// VisibleSceneBounds — what the camera frames and where a section starts
//
// Feeds FitCameraToDocument and a new section's default cut. On an assembly it
// must walk to the LEAF parts, place each by its world transform, apply the
// explode offset and skip hidden occurrences. Bounding only the top level put
// the camera and the default cut in the wrong place for a nested model; the
// only thing pinning that today is a screenshot.
// ---------------------------------------------------------------------------

TEST_CASE("scene bounds cover an off-origin part", "[actions][camera]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  AddBox(doc, glm::vec3(5.0f, 30.0f, -8.0f), 10, 20, 6);
  doc.Regenerate();

  glm::vec3 lo(0.0f), hi(0.0f);
  REQUIRE(ui::VisibleSceneBounds(state, lo, hi));
  CHECK_THAT(lo.x, WithinAbs(5.0f, 1e-4));
  CHECK_THAT(lo.y, WithinAbs(30.0f, 1e-4));
  CHECK_THAT(lo.z, WithinAbs(-8.0f, 1e-4));
  CHECK_THAT(hi.x, WithinAbs(15.0f, 1e-4));
  CHECK_THAT(hi.y, WithinAbs(50.0f, 1e-4));
  CHECK_THAT(hi.z, WithinAbs(-2.0f, 1e-4));
}

// A downloaded STEP's faces are B-splines, and the conservative box bounds
// one by its control points: the SO-101 wrist bracket (62 x 36 x 78 mm) read
// 164 x 345 x 156, and the fit framed a speck. A NURBS cylinder turned 45
// degrees about its axis puts its arcs' corner poles out at R*sqrt(2).
TEST_CASE("the camera fit frames a B-spline part by its tight box",
          "[actions][camera]") {
  namespace fs = std::filesystem;
  gp_Trsf turn;
  turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), M_PI / 4.0);
  const TopoDS_Shape cylinder =
      BRepBuilderAPI_Transform(BRepPrimAPI_MakeCylinder(10.0, 10.0).Shape(),
                               turn, /*copy=*/true)
          .Shape();
  const TopoDS_Shape nurbs = BRepBuilderAPI_NurbsConvert(cylinder).Shape();
  // The same cylinder as a file, analytic or as B-splines; framed alike.
  const auto framed = [](const TopoDS_Shape& shape, const char* tag,
                         glm::vec3& lo, glm::vec3& hi, glm::vec3& clo,
                         glm::vec3& chi) {
    const fs::path path =
        fs::temp_directory_path() / ("designer_fit_" + std::string(tag) + "_" +
                                     std::to_string(::getpid()) + ".brep");
    REQUIRE(BRepTools::Write(shape, path.string().c_str()));
    ui::AppState state = MakeHeadlessState();
    Camera camera;
    state.camera = &camera;
    state.viewportPos = glm::vec2(0.0f, 0.0f);
    state.viewportSize = glm::vec2(1000.0f, 700.0f);
    camera.SetAspectRatio(1000.0f / 700.0f);
    auto imp = std::make_unique<ImportFeature>(tag, path.string());
    imp->keepOrigin = true;
    state.document->AddFeature(std::move(imp));
    state.document->Regenerate();
    fs::remove(path);
    REQUIRE(state.document->GetBodies().size() == 1);
    REQUIRE(ui::VisibleSceneBounds(state, lo, hi, /*tight=*/true));
    REQUIRE(ui::VisibleSceneBounds(state, clo, chi));
    ui::FitCameraToDocument(state, 0.0f);
    return camera.GetDistance();
  };
  glm::vec3 lo, hi, clo, chi, plo, phi, pclo, pchi;
  const float nurbsDistance = framed(nurbs, "nurbs", lo, hi, clo, chi);
  const float plainDistance = framed(cylinder, "plain", plo, phi, pclo, pchi);
  CHECK_THAT(lo.x, WithinAbs(-10.0f, 0.01));
  CHECK_THAT(hi.y, WithinAbs(10.0f, 0.01));
  // The premise: the conservative box is the inflated one.
  CHECK(chi.x > 12.0f);
  CHECK_THAT(nurbsDistance, WithinAbs(plainDistance, 0.01f * plainDistance));
}

TEST_CASE("an empty document has no bounds to frame", "[actions][camera]") {
  ui::AppState state = MakeHeadlessState();
  glm::vec3 lo(0.0f), hi(0.0f);
  // False, not a zero-size box at the origin — the caller must be able to tell
  // "nothing to frame" from "something tiny at the origin", or an empty tab
  // slams the camera to a point.
  CHECK_FALSE(ui::VisibleSceneBounds(state, lo, hi));
}

TEST_CASE("assembly bounds place each occurrence and skip hidden ones",
          "[actions][camera][assembly]") {
  ui::AppState state = MakeHeadlessState();

  // One part: a 10x10x10 box at the origin.
  Document& part = *state.document;
  AddBox(part, glm::vec3(0.0f), 10, 10, 10);
  part.Regenerate();
  REQUIRE(part.GetBodies().size() == 1);
  const uint64_t partId = state.parts[state.activePart].id;

  const size_t asmIndex = ui::AddAssembly(state, "Asm");
  REQUIRE(state.assembly != nullptr);
  (void)asmIndex;

  Occurrence a; // at the origin
  a.partId = partId;
  a.name = "a";
  state.assembly->AddOccurrence(a);

  Occurrence b; // 100 along +X — this is what a top-level-only walk misses
  b.partId = partId;
  b.name = "b";
  b.position = glm::vec3(100.0f, 0.0f, 0.0f);
  state.assembly->AddOccurrence(b);

  glm::vec3 lo(0.0f), hi(0.0f);
  REQUIRE(ui::VisibleSceneBounds(state, lo, hi));
  CHECK_THAT(lo.x, WithinAbs(0.0f, 1e-3));
  CHECK_THAT(hi.x, WithinAbs(110.0f, 1e-3)); // 100 + the box's own 10

  // Hiding the far one must pull the bounds back in — otherwise the camera
  // frames empty space around something the user cannot see.
  state.assembly->GetOccurrences()[1].visible = false;
  glm::vec3 lo2(0.0f), hi2(0.0f);
  REQUIRE(ui::VisibleSceneBounds(state, lo2, hi2));
  CHECK_THAT(hi2.x, WithinAbs(10.0f, 1e-3));
}

TEST_CASE("assembly bounds rotate a placed part's corners",
          "[actions][camera][assembly]") {
  // A rotated part is where transforming only the min/max corners is wrong:
  // the rotated box's extent comes from corners that were neither. All eight
  // have to be transformed.
  ui::AppState state = MakeHeadlessState();
  Document& part = *state.document;
  AddBox(part, glm::vec3(0.0f), 20, 2, 2); // a long thin bar along +X
  part.Regenerate();
  const uint64_t partId = state.parts[state.activePart].id;

  ui::AddAssembly(state, "Asm");
  Occurrence o;
  o.partId = partId;
  o.name = "bar";
  o.orientation = glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 0, 1));
  state.assembly->AddOccurrence(o);

  glm::vec3 lo(0.0f), hi(0.0f);
  REQUIRE(ui::VisibleSceneBounds(state, lo, hi));
  // Rotated 90 deg about +Z, the 20-long X extent becomes the Y extent.
  CHECK_THAT(hi.y - lo.y, WithinAbs(20.0f, 1e-3));
  CHECK_THAT(hi.x - lo.x, WithinAbs(2.0f, 1e-3));
}

// A --headless open bounds nothing exactly: the camera is framed on the cheap
// boxes and the exact fit waits for the first look, which frames it exactly
// as the open used to (docs/rendering/README.md
// #the-camera-fit-waits-for-a-look). Bounding every body before the open
// answered tripled the OM615's open on every agent instance, picture or none.
// A part of thousands of bodies (a car imported from one STEP) asked for all
// their volumes, boxes or digests at once held the frame 12-40 s: the open's
// answer and the first save. The body-measures job takes them on deep copies
// off the frame and files them under the document's shapes, the same bits
// the frame would have computed (docs/ui/long-operations.md#body-measures).
TEST_CASE("a part's body measures are taken off the frame, the same bits",
          "[actions][measure]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  // Bodies apart, each of its own size.
  for (int i = 0; i < 70; i++)
    AddBox(doc, glm::vec3(20.0f * static_cast<float>(i), 0.0f, 0.0f),
           5.0 + 0.1 * i, 8.0, 3.0 + 0.01 * i);
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 70);
  constexpr unsigned kAll =
      ui::kMeasureTightBox | ui::kMeasureVolume | ui::kMeasureDigest;
  // Fewer missing than the caller's floor: nothing is started.
  CHECK(ui::StartBodyMeasures(state, doc, kAll, 71) == nullptr);
  REQUIRE(ui::BodiesMissingMeasures(doc, kAll).size() == 70);

  const auto landed = ui::StartBodyMeasures(state, doc, kAll);
  REQUIRE(landed != nullptr);
  ui::JoinBackgroundJobs(state, "body-measures");
  CHECK(landed->load());
  CHECK(ui::BodiesMissingMeasures(doc, kAll).empty());

  // Every ask now reads a memo: no box and no digest computed here.
  const size_t boxes = CADShape::TightBoxesComputedOnThisThread();
  const size_t digests = inputhash::ShapeDigestsComputedOnThisThread();
  for (const Body& b : doc.GetBodies()) {
    glm::dvec3 lo, hi, lo2, hi2;
    b.shape.GetBoundingBox(lo, hi, /*tight=*/true);
    b.shape.ExactBoxUnmemoized(lo2, hi2);
    CHECK(lo == lo2);
    CHECK(hi == hi2);
    cad::Integral own;
    b.shape.OwnIntegralUnmemoized(own);
    CHECK(b.shape.Volume() == own.volume);
    CHECK(inputhash::DigestOf(b.shape) ==
          inputhash::ShapeDigestOf(b.shape.GetShape()));
  }
  CHECK(CADShape::TightBoxesComputedOnThisThread() == boxes);
  CHECK(inputhash::ShapeDigestsComputedOnThisThread() == digests);
}

// The memos hold each shape they remember, so the shapes an edit or a solve
// replaced lived on in them until their rings pushed them out: each new pose
// of the FS car's steering rack kept its ten route parts' old bodies, with
// the triangulation a draw wrote into them, about 20 MB a pose. The entries
// no one else holds are let go as the session goes, not only when the
// project closes (docs/architecture.md#a-closed-project-is-let-go).
TEST_CASE("the shapes an edit replaced are let go by the memos as it goes",
          "[actions][memory]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  AddBox(doc, glm::vec3(0.0f), 10.0, 8.0, 3.0);
  doc.Regenerate();
  const auto held = [] {
    size_t n = 0;
    for (const auto& [t, k] : CADShape::MemoHeldShapes())
      n += k;
    for (const auto& [t, k] : inputhash::HeldShapeDigests())
      n += k;
    return n;
  };
  (void)ui::ForgetUnheldShapeMemos(); // what earlier tests left
  const size_t before = held();
  constexpr int kEdits = 20;
  for (int i = 0; i < kEdits; i++) {
    auto* box = dynamic_cast<BoxFeature*>(doc.GetFeature(0));
    REQUIRE(box != nullptr);
    box->width = ExprValue(11.0 + i);
    doc.Regenerate();
    REQUIRE(doc.GetBodies().size() == 1);
    // What an answer's digest and a save ask of the new body.
    const CADShape& shape = doc.GetBodies()[0].shape;
    (void)shape.Volume();
    glm::dvec3 lo, hi;
    shape.GetBoundingBox(lo, hi, /*tight=*/true);
    (void)inputhash::DigestOf(shape);
    // The regeneration cache keeps earlier builds on purpose; on the car
    // the route parts keep only their last runs. Here nothing but the
    // memos is to hold the shapes this edit replaced.
    doc.ClearRegenCache();
    ui::TrimShapeMemos(state, /*minIntervalS=*/0.0);
  }
  // The live body's entries, not one per edit.
  CHECK(held() < before + 8);
  CHECK(held() > before); // the premise: the live body is remembered
}

#if defined(__GLIBC__) && !defined(__SANITIZE_ADDRESS__)
namespace {
double ResidentMb() {
  std::ifstream statm("/proc/self/statm");
  size_t pages = 0, resident = 0;
  statm >> pages >> resident;
  return static_cast<double>(resident) *
         static_cast<double>(sysconf(_SC_PAGESIZE)) / 1048576.0;
}
} // namespace

// glibc keeps freed heap in its arenas, and the heap an edit and its draw
// churn is freed between blocks that live on: it stayed resident, and the
// FS car's rack set to 200 new values grew 3.0 MB a value where 2.0 MB is
// held. The memo round after an edit hands it back, off the frame
// (docs/architecture.md#a-closed-project-is-let-go).
TEST_CASE("the heap an edit freed goes back to the system after it",
          "[actions][memory]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  AddBox(doc, glm::vec3(0.0f), 10.0, 8.0, 3.0);
  doc.Regenerate();
  ui::TrimShapeMemos(state, /*minIntervalS=*/0.0);
  ui::WaitFreedHeapReturned();
  // 64 MB in 4 KB blocks, every sixteenth kept: what is freed lies between
  // live blocks, where only a trim gives it back.
  constexpr size_t kBlocks = 16384, kBlock = 4096;
  std::vector<char*> blocks(kBlocks);
  for (char*& b : blocks) {
    b = static_cast<char*>(std::malloc(kBlock));
    REQUIRE(b != nullptr);
    std::memset(b, 1, kBlock);
  }
  for (size_t i = 0; i < kBlocks; i++)
    if (i % 16 != 0) {
      std::free(blocks[i]);
      blocks[i] = nullptr;
    }
  const double churned = ResidentMb();
  // An edit: the project's stamp moves, so the round runs.
  auto* box = dynamic_cast<BoxFeature*>(doc.GetFeature(0));
  REQUIRE(box != nullptr);
  box->width = ExprValue(12.0);
  doc.Regenerate();
  ui::TrimShapeMemos(state, /*minIntervalS=*/0.0);
  ui::WaitFreedHeapReturned();
  const double after = ResidentMb();
  INFO("resident " << churned << " MB after the churn, " << after
                   << " MB after the round");
  CHECK(churned - after > 32.0);
  for (char* b : blocks)
    std::free(b);
}
#endif

TEST_CASE("a headless open leaves the exact camera fit to the first look",
          "[actions][camera][assembly]") {
  namespace fs = std::filesystem;
  const fs::path tmp = fs::temp_directory_path() /
                       ("designer_fit_lazy_" + std::to_string(::getpid()));
  fs::remove_all(tmp);
  fs::create_directories(tmp);
  // A B-spline part, whose cheap box (its control points) is wider than the
  // exact one: framed on the cheap boxes, the camera stands further off, so
  // a fit that never happened would show.
  gp_Trsf turn;
  turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), M_PI / 4.0);
  const fs::path brep = tmp / "nurbs.brep";
  REQUIRE(BRepTools::Write(
      BRepBuilderAPI_NurbsConvert(
          BRepBuilderAPI_Transform(BRepPrimAPI_MakeCylinder(10.0, 40.0).Shape(),
                                   turn, /*copy=*/true)
              .Shape())
          .Shape(),
      brep.string().c_str()));
  const fs::path dir = tmp / "fit.lob";
  {
    ui::AppState state = MakeHeadlessState();
    std::vector<uint64_t> partIds;
    for (int i = 0; i < 6; i++) {
      if (i > 0)
        ui::AddPart(state, "Part " + std::to_string(i + 1));
      if (i == 0) {
        auto imp = std::make_unique<ImportFeature>("nurbs", brep.string());
        imp->keepOrigin = true;
        state.document->AddFeature(std::move(imp));
      } else {
        AddBox(*state.document, glm::vec3(0.0f), 5.0 + i, 8.0, 3.0 * i);
      }
      state.document->Regenerate();
      REQUIRE(state.document->GetBodies().size() == 1);
      partIds.push_back(state.parts[state.activePart].id);
    }
    ui::AddAssembly(state, "Asm");
    REQUIRE(state.assembly != nullptr);
    for (int k = 0; k < 60; k++) {
      Occurrence o;
      o.partId = partIds[static_cast<size_t>(k) % partIds.size()];
      o.name = "o" + std::to_string(k);
      o.position = glm::vec3(40.0f * static_cast<float>(k % 10),
                             30.0f * static_cast<float>(k / 10), 0.0f);
      state.assembly->AddOccurrence(o);
    }
    std::string error;
    REQUIRE(ui::SaveProject(state, dir.string(), &error));
  }
  // Opened as a --headless instance that can draw: no window, a capture
  // installed (it is never called).
  Camera camera, eagerCamera;
  const auto open = [&](ui::AppState& state, Camera& cam) {
    state.camera = &cam;
    state.viewportPos = glm::vec2(0.0f, 0.0f);
    state.viewportSize = glm::vec2(1000.0f, 700.0f);
    cam.SetAspectRatio(1000.0f / 700.0f);
    state.captureRaster = [](const ui::AppState::RasterStill&, ui::RasterFrame*,
                             std::string*, std::string*) { return false; };
    CADShape::ForgetSharedTightBoxes(); // nothing a memo read could answer
    const size_t before = CADShape::TightBoxesComputedOnThisThread();
    std::string error;
    REQUIRE(ui::OpenProject(state, dir.string(), &error));
    REQUIRE(state.assembly != nullptr);
    return CADShape::TightBoxesComputedOnThisThread() - before;
  };
  // What the open framed when it framed exactly: the same open, then the fit
  // it used to make.
  ui::AppState eager;
  (void)open(eager, eagerCamera);
  ui::FitCameraToDocument(eager);
  REQUIRE_FALSE(ui::CameraFitPending(eager));

  ui::AppState state;
  // The cost: the open bounded nothing exactly.
  CHECK(open(state, camera) == 0);
  REQUIRE(ui::CameraFitPending(state));
  // The premise: the cheap framing is not the exact one.
  CHECK(std::abs(camera.GetDistance() - eagerCamera.GetDistance()) >
        1e-3f * eagerCamera.GetDistance());

  const auto sameCamera = [](const Camera& a, const Camera& b) {
    for (int i = 0; i < 3; i++) {
      CHECK_THAT(a.GetPosition()[i], WithinAbs(b.GetPosition()[i], 1e-9));
      CHECK_THAT(a.GetTarget()[i], WithinAbs(b.GetTarget()[i], 1e-9));
    }
    CHECK_THAT(a.GetDistance(), WithinAbs(b.GetDistance(), 1e-9));
  };
  SECTION("the first look frames it exactly as the open did") {
    const size_t before = CADShape::TightBoxesComputedOnThisThread();
    ui::SettleCameraFit(state);
    CHECK(CADShape::TightBoxesComputedOnThisThread() > before); // moved here
    CHECK_FALSE(ui::CameraFitPending(state));
    sameCamera(camera, eagerCamera);
  }
  SECTION("at the aspect the open saw, whatever the look changed first") {
    camera.SetAspectRatio(0.5f);
    ui::SettleCameraFit(state);
    camera.SetAspectRatio(1000.0f / 700.0f);
    sameCamera(camera, eagerCamera);
  }
  SECTION("a camera moved since keeps its framing") {
    camera.SetDistance(camera.GetDistance() * 2.0f);
    const glm::vec3 eye = camera.GetPosition();
    CHECK_FALSE(ui::CameraFitPending(state));
    ui::SettleCameraFit(state);
    CHECK(camera.GetPosition() == eye);
  }
  SECTION("any fit supersedes it") {
    ui::FitCameraToDocument(state, 2.0f);
    CHECK_FALSE(ui::CameraFitPending(state));
  }
  SECTION("another tab's look leaves it for the open's tab") {
    const int asmTab = state.activePart;
    ui::AddPart(state, "Empty"); // nothing to frame: the camera stays
    CHECK_FALSE(ui::CameraFitPending(state));
    ui::SettleCameraFit(state);
    ui::SetActivePart(state, static_cast<size_t>(asmTab));
    REQUIRE(ui::CameraFitPending(state));
    ui::SettleCameraFit(state);
    sameCamera(camera, eagerCamera);
  }
  fs::remove_all(tmp);
}

// The first set_active_part to a big assembly bounded every body exactly on
// the main thread, 3-6 s for the FS car and for three of them in one.
TEST_CASE("a tab's first visit bounds nothing exactly; its first look does",
          "[actions][camera][assembly]") {
  Camera camera;
  ui::AppState state = MakeHeadlessState();
  state.camera = &camera;
  state.viewportSize = glm::vec2(1000.0f, 700.0f);
  camera.SetAspectRatio(1000.0f / 700.0f);
  // A --headless instance that can draw; never called.
  state.captureRaster = [](const ui::AppState::RasterStill&, ui::RasterFrame*,
                           std::string*, std::string*) { return false; };
  AddBox(*state.document, glm::vec3(0.0f), 5.0, 8.0, 3.0);
  state.document->Regenerate();
  const uint64_t part = state.parts[state.activePart].id;
  // Filled while another tab is in front, as import_assembly fills one.
  const size_t tab = ui::AddAssembly(state, "Never shown");
  ui::SetActivePart(state, tab);
  AssemblyDocument* asmDoc = state.assembly.get();
  REQUIRE(asmDoc != nullptr);
  ui::SetActivePart(state, 0);
  for (int k = 0; k < 60; k++) {
    Occurrence o;
    o.partId = part;
    o.name = "o" + std::to_string(k);
    o.position = glm::dvec3(40.0 * k, 0.0, 0.0);
    asmDoc->AddOccurrence(o);
  }
  state.parts[tab].everFramed = false;
  REQUIRE(state.document->Regenerate());
  CADShape::ForgetSharedTightBoxes();
  const float before = camera.GetDistance();
  const size_t computed = CADShape::TightBoxesComputedOnThisThread();
  ui::SetActivePart(state, tab);
  REQUIRE(state.assembly != nullptr);
  CHECK(CADShape::TightBoxesComputedOnThisThread() == computed);
  CHECK(ui::CameraFitPending(state));
  CHECK(camera.GetDistance() > 2.0f * before); // framed all the same
  ui::SettleCameraFit(state);
  const float settled = camera.GetDistance();
  ui::FitCameraToDocument(state);
  CHECK_THAT(camera.GetDistance(), WithinAbs(settled, 1e-9));
  // Only the first: the framing is the user's after it.
  ui::SetActivePart(state, 0);
  ui::SetActivePart(state, tab);
  CHECK_FALSE(ui::CameraFitPending(state));
}

#ifdef HAVE_PLANEGCS
// A project variable's undo puts back the sketches it moved, not only its
// value, so a part set, undone, saved and opened is not built again.
TEST_CASE("undoing a project variable leaves every part as it was",
          "[actions][variables][baked]") {
  namespace fs = std::filesystem;
  ui::AppState state = MakeHeadlessState();
  REQUIRE(ui::SetProjectVariable(state, "rise", "12", ""));
  // A triangle with one dimension and no place of its own.
  auto sk = std::make_unique<SketchFeature>("S", SketchPlane(PlaneType::XY));
  using K = sketch::ConstraintKind;
  const uint32_t a = sk->AddEntity(sketch::Line{{0, 0}, {40, 0}});
  const uint32_t b = sk->AddEntity(sketch::Line{{40, 0}, {40, 10}});
  const uint32_t c = sk->AddEntity(sketch::Line{{40, 10}, {0, 0}});
  sk->constraints.push_back({K::Coincident, {b, 0}, {a, 1}});
  sk->constraints.push_back({K::Coincident, {c, 0}, {b, 1}});
  sk->constraints.push_back({K::Coincident, {c, 1}, {a, 0}});
  sk->constraints.push_back({K::Horizontal, {a, 0}});
  sk->constraints.push_back({K::Vertical, {b, 0}});
  sketch::Constraint rise{K::Distance, {b, 0}, {b, 1}, 10.0};
  rise.valueExpr = "rise";
  sk->constraints.push_back(rise);
  state.document->AddFeature(std::move(sk));
  const uint64_t sketchId = state.document->GetFeature(0)->GetId();
  state.document->AddFeature(std::make_unique<ExtrudeFeature>(
      "Pad", sketchId, 5.0, ExtrudeMode::NewBody));
  const auto recipe = [&] {
    return DocumentIO::FeatureToJson(*state.document->GetFeature(0));
  };
  const nlohmann::json was = recipe();
  REQUIRE(ui::SetProjectVariable(state, "rise", "31.7", ""));
  const nlohmann::json set = recipe();
  REQUIRE(set != was);
  REQUIRE(ui::UndoProjectVars(state));
  CHECK(recipe() == was);
  CHECK(state.document->LastRegenStats().executed == 0);
  REQUIRE(ui::RedoProjectVars(state));
  CHECK(recipe() == set);
  REQUIRE(ui::UndoProjectVars(state));
  CHECK(recipe() == was);

  const fs::path dir = fs::temp_directory_path() /
                       ("designer_var_undo_" + std::to_string(::getpid())) /
                       "undo.lob";
  std::string error;
  REQUIRE(ui::SaveProject(state, dir.string(), &error));
  {
    ui::AppState again = MakeHeadlessState();
    REQUIRE(ui::OpenProject(again, dir.string(), &error));
    CHECK(again.document->LastRegenStats().executed == 0);
  }
  fs::remove_all(dir.parent_path());

  // A sketch edited since keeps the edit.
  REQUIRE(ui::SetProjectVariable(state, "rise", "20", ""));
  auto* sketch = dynamic_cast<SketchFeature*>(state.document->GetFeature(0));
  REQUIRE(sketch != nullptr);
  for (sketch::Entity& e : sketch->entities) {
    auto& line = std::get<sketch::Line>(e);
    line.a.x += 100.0;
    line.b.x += 100.0;
  }
  state.document->Regenerate();
  REQUIRE(ui::UndoProjectVars(state));
  CHECK(std::get<sketch::Line>(sketch->entities[0]).a.x > 50.0);
}
#endif

// What a listing without `bounds` must not do, counted: a box is kept once
// it is computed, so after the first bounded listing both take the same time
// and no clock tells them apart.
TEST_CASE("list_occurrences bounds a placement only when bounds is asked",
          "[actions][assembly][rpc]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  AddBox(*state.document, glm::vec3(0.0f), 5.0, 8.0, 3.0);
  state.document->Regenerate();
  REQUIRE(state.document->GetBodies().size() == 1);
  const uint64_t part = state.parts[state.activePart].id;
  const auto place = [&](uint64_t id, OccurrenceRef kind, double x) {
    Occurrence o;
    o.partId = id;
    o.refKind = kind;
    o.name = "o" + std::to_string(static_cast<int>(x));
    o.position = glm::dvec3(x, 0.0, 0.0);
    state.assembly->AddOccurrence(o);
  };
  ui::SetActivePart(state, ui::AddAssembly(state, "Sub"));
  REQUIRE(state.assembly != nullptr);
  const uint64_t sub = state.parts[state.activePart].id;
  place(part, OccurrenceRef::Part, 0.0);
  place(part, OccurrenceRef::Part, 40.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Top"));
  place(sub, OccurrenceRef::Assembly, 0.0);
  place(part, OccurrenceRef::Part, 100.0);

  CADShape::ForgetSharedTightBoxes(); // nothing a memo read could answer
  const auto list = [&](const nlohmann::json& params, size_t& computed) {
    const remote::RpcParams p{params};
    const size_t before = CADShape::TightBoxesComputedOnThisThread();
    const auto r = remote::HandleAssemblyRpc(state, "list_occurrences", p);
    computed = CADShape::TightBoxesComputedOnThisThread() - before;
    REQUIRE(r.has_value());
    return r->at("occurrences");
  };
  size_t plain = 0, bounded = 0;
  const nlohmann::json rows = list(nlohmann::json::object(), plain);
  CHECK(plain == 0);
  REQUIRE(rows.size() == 2);
  CHECK(rows[0].at("leaf_count") == 2);
  CHECK_FALSE(rows[0].contains("bbox_min"));
  // The count sees a bounded listing: the two leaves share one box.
  const nlohmann::json boxed = list({{"bounds", true}}, bounded);
  CHECK(bounded > 0);
  const double width = boxed[0].at("bbox_max")[0].get<double>() -
                       boxed[0].at("bbox_min")[0].get<double>();
  CHECK(width > 40.0);
}

#ifdef HAVE_TERMINAL
// The terminal panel's LIFECYCLE, headlessly.
//
// This half used to live only in the GUI suite, in a test that also asserted
// docking — and that test is the one which failed when it ran behind
// cam/tool_window_follows_the_viewport, invisibly, because the shard
// partition happened to separate them
// (docs/ui/testing.md#independence-any-partition-is-valid). Splitting it puts
// the assertions that are not about widgets somewhere a dock node cannot reach
// them: NewTerminalTab, ShutdownTerminal and TerminalRunning are free functions
// over AppState with no ImGui in them, so they run here in milliseconds rather
// than ~1 s on a GPU.
//
// What CANNOT move is the docking, which is genuinely about ImGui. It stays
// in GuiTestsTerminal.cpp, where a case now exercises the layout rebuild
// deliberately instead of inheriting it from a CAM test.
//
// What this does NOT pin, despite the obvious temptation: the `everStarted`
// latch of 2eda31d, where turning the preference off and on left a panel that
// could never start a shell again. That bug cannot be re-armed — writing this
// test is what turned up that nothing had READ the field since the fix, so it
// was deleted. Forgetting the sessions is what carries the behaviour now, and
// the session-count checks below are what hold it.
TEST_CASE("terminal: a tab starts a shell, and shutdown really ends it",
          "[actions][terminal]") {
  ui::AppState state = MakeHeadlessState();

  CHECK(!ui::TerminalRunning(state)); // nothing runs until asked
  CHECK(ui::TerminalSessionCount(state) == 0);

  // The panel's own path: opening it with no sessions calls exactly this.
  ui::NewTerminalTab(state);
  CHECK(ui::TerminalRunning(state));
  CHECK(ui::TerminalSessionCount(state) == 1);

  // "Ends the session rather than hiding it" — a process kept alive behind a
  // closed panel is a process nobody can see, and on this app that process is
  // usually a Claude Code session holding the instance's port.
  //
  // The FORGETTING is what these two lines actually pin (verified by
  // sabotage: killing without forgetting fails them). Whether the child is
  // reaped is not observable from here — Session's destructor ends the pty,
  // so removing the explicit Terminate() call leaves both checks green.
  ui::ShutdownTerminal(state);
  CHECK(!ui::TerminalRunning(state));
  CHECK(ui::TerminalSessionCount(state) == 0); // forgotten, not just killed

  // And the panel opens again afterwards, from a clean slate.
  ui::NewTerminalTab(state);
  CHECK(ui::TerminalRunning(state));
  CHECK(ui::TerminalSessionCount(state) == 1);

  ui::ShutdownTerminal(state); // no pty left behind for the next test
}
#endif

// The prompt pill must not run underneath the floating tool window.
//
// Both are anchored to the same viewport at the same height: the tool window
// top-right, the pill centred. A dogfooding round found the Hole tool's
// "Step 2 of 3" pill printed straight across its own dialog's first row —
// in every screenshot anyone had ever taken of a tool session, which is how
// long it had been there without being written down as a defect.
//
// This is arithmetic, not a widget, and the pill is drawn to a foreground
// draw list that no GUI test can address. So it is pinned here instead —
// the trigger the architecture review names for writing a headless test
// beside a GUI one.
TEST_CASE("prompt pill keeps clear of the tool window", "[actions][overlay]") {
  ui::AppState state = MakeHeadlessState();
  state.viewportPos = glm::vec2(200.0f, 50.0f);
  state.viewportSize = glm::vec2(1000.0f, 700.0f);
  const glm::vec2 text(300.0f, 16.0f);
  const float y = state.viewportPos.y + 34.0f;
  state.toolWindowLastFrame = 0; // drawn this frame (no ImGui context: 0)

  SECTION("no tool window: centred on the viewport") {
    state.toolWindowRect = glm::vec4(0.0f);
    const glm::vec4 r = ui::PromptPillRect(state, y, text);
    const float centre = state.viewportPos.x + state.viewportSize.x * 0.5f;
    CHECK_THAT((r.x + r.z) * 0.5f, WithinAbs(centre, 0.5f));
  }

  SECTION("tool window at the same height: the pill clears its left edge") {
    // Where BeginToolWindowFrame puts it: top-right, 12 px in. The WIDTH
    // matters and is the reason this section is written twice over: a
    // narrow tool window does not reach the centred pill at all, so the
    // assertion passes with the clamp deleted and proves nothing. 420 px is
    // the Hole tool's rough width — the case the dogfooding round hit.
    const float twRight = state.viewportPos.x + state.viewportSize.x - 12.0f;
    state.toolWindowRect =
        glm::vec4(twRight - 420.0f, y - 10.0f, twRight, y + 200.0f);
    // Unclamped, a pill this wide centred on the viewport WOULD overlap:
    // that is what makes the next line a real assertion.
    const float centre = state.viewportPos.x + state.viewportSize.x * 0.5f;
    REQUIRE(centre + text.x * 0.5f > state.toolWindowRect.x);
    const glm::vec4 r = ui::PromptPillRect(state, y, text);
    CHECK(r.z <= state.toolWindowRect.x); // the whole pill, not just its centre
  }

  SECTION("tool window BELOW the pill does not move it") {
    // The check is against the pill's own band, not merely "a window exists":
    // a tool window further down the viewport is not in the way, and shoving
    // the pill left for it would be a different wrong answer.
    state.toolWindowRect = glm::vec4(900.0f, y + 400.0f, 1150.0f, y + 600.0f);
    const glm::vec4 r = ui::PromptPillRect(state, y, text);
    const float centre = state.viewportPos.x + state.viewportSize.x * 0.5f;
    CHECK_THAT((r.x + r.z) * 0.5f, WithinAbs(centre, 0.5f));
  }

  SECTION("a closed tool window's rect does not move it") {
    // Nothing clears the rect when the window closes; only the frame it last
    // drew says it is gone. The rect alone kept the pill pushed left of a
    // window that had closed long before.
    const float twRight = state.viewportPos.x + state.viewportSize.x - 12.0f;
    state.toolWindowRect =
        glm::vec4(twRight - 420.0f, y - 10.0f, twRight, y + 200.0f);
    state.toolWindowLastFrame = -2; // never drawn, or closed frames ago
    const glm::vec4 r = ui::PromptPillRect(state, y, text);
    const float centre = state.viewportPos.x + state.viewportSize.x * 0.5f;
    CHECK_THAT((r.x + r.z) * 0.5f, WithinAbs(centre, 0.5f));
  }

  SECTION("a pill too wide to fit beside it is never pushed off-screen") {
    // A cramped pill that overlaps slightly beats one whose text starts
    // outside the viewport, where it cannot be read at all.
    const float twRight = state.viewportPos.x + state.viewportSize.x - 12.0f;
    state.toolWindowRect =
        glm::vec4(twRight - 900.0f, y - 10.0f, twRight, y + 200.0f);
    const glm::vec4 r = ui::PromptPillRect(state, y, glm::vec2(700.0f, 16.0f));
    CHECK(r.x >= state.viewportPos.x);
  }
}

// ---------------------------------------------------------------------------
// LargestFreeRect and the fit into it (docs/ui/README.md#viewport)
//
// Fit framed the model in the whole viewport, and the tool window, the view
// cube and CAM's windows draw over it. The fit now frames it in the largest
// rectangle none of them cover; the rect is pure arithmetic and the solve
// needs a camera, not a GPU, so both are pinned here.
// ---------------------------------------------------------------------------

TEST_CASE("the largest free rect avoids what covers the viewport",
          "[actions][camera]") {
  const glm::vec4 view(100.0f, 50.0f, 1100.0f, 750.0f); // 1000 x 700
  // The view cube's place: bottom right, 116 px in.
  const glm::vec4 cube(984.0f, 634.0f, 1092.0f, 742.0f);

  SECTION("no obstacle: the view itself") {
    const glm::vec4 r = ui::LargestFreeRect(view, {});
    CHECK(r == view);
  }

  SECTION("a tall tool window and the cube leave the left band") {
    const glm::vec4 tool(740.0f, 62.0f, 1088.0f, 600.0f);
    const glm::vec4 r = ui::LargestFreeRect(view, {tool, cube});
    CHECK(r == glm::vec4(100.0f, 50.0f, 740.0f, 750.0f));
  }

  SECTION("a short wide window leaves the band below it") {
    // A Fillet with two rows: the strip beside it is narrow, the space
    // under it is most of the viewport.
    const glm::vec4 tool(500.0f, 62.0f, 1088.0f, 160.0f);
    const glm::vec4 r = ui::LargestFreeRect(view, {tool, cube});
    // Below the window, left of the cube, to the bottom.
    CHECK(r == glm::vec4(100.0f, 160.0f, 984.0f, 750.0f));
  }

  SECTION("obstacles outside the view are ignored, and clipped at its edge") {
    const glm::vec4 outside(1200.0f, 0.0f, 1400.0f, 900.0f);
    CHECK(ui::LargestFreeRect(view, {outside}) == view);
    // Hanging off the left edge: only the part inside it costs anything.
    const glm::vec4 hanging(0.0f, 50.0f, 150.0f, 750.0f);
    CHECK(ui::LargestFreeRect(view, {hanging}) ==
          glm::vec4(150.0f, 50.0f, 1100.0f, 750.0f));
  }

  SECTION("an empty or non-finite obstacle is dropped") {
    const glm::vec4 empty(400.0f, 400.0f, 400.0f, 500.0f);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const glm::vec4 bad(nan, 0.0f, 600.0f, 800.0f);
    CHECK(ui::LargestFreeRect(view, {empty, bad}) == view);
  }
}

TEST_CASE("fit lands every corner in the free rect, and fills it",
          "[actions][camera]") {
  ui::AppState state = MakeHeadlessState();
  Camera camera;
  state.camera = &camera;
  state.viewportPos = glm::vec2(100.0f, 50.0f);
  state.viewportSize = glm::vec2(1000.0f, 700.0f);
  camera.SetAspectRatio(state.viewportSize.x / state.viewportSize.y);
  // A long part, off the origin, seen from an oblique angle: the near end
  // of a long part is what the old after-the-fact pan let reach under the
  // window.
  AddBox(*state.document, glm::vec3(40.0f, -10.0f, 5.0f), 200, 40, 20);
  state.document->Regenerate();
  camera.SnapToView(glm::normalize(glm::vec3(1.0f, -1.2f, 0.8f)),
                    glm::vec3(0.0f, 0.0f, 1.0f));

  glm::vec4 expect(state.viewportPos, state.viewportPos + state.viewportSize);
  float forAspect = 0.0f;
  SECTION("a window and the cube over the right") {
    state.viewportObstacles = {{740.0f, 62.0f, 1088.0f, 600.0f},
                               {984.0f, 634.0f, 1092.0f, 742.0f}};
    expect = glm::vec4(100.0f, 50.0f, 740.0f, 750.0f);
  }
  SECTION("a short window: the band under it") {
    state.viewportObstacles = {{500.0f, 62.0f, 1088.0f, 160.0f},
                               {984.0f, 634.0f, 1092.0f, 742.0f}};
    expect = glm::vec4(100.0f, 160.0f, 984.0f, 750.0f);
  }
  SECTION("a sliver of free space: the whole viewport instead") {
    // Less than half the width is free; a model squeezed into that is worse
    // than one a movable window partly covers.
    state.viewportObstacles = {{450.0f, 50.0f, 1100.0f, 750.0f}};
  }
  SECTION("a still frames the whole picture, overlays or not") {
    state.viewportObstacles = {{740.0f, 62.0f, 1088.0f, 600.0f}};
    forAspect = camera.GetAspectRatio();
  }
  ui::FitCameraToDocument(state, forAspect);

  glm::vec2 lo(FLT_MAX), hi(-FLT_MAX);
  for (int i = 0; i < 8; i++) {
    const glm::vec3 p((i & 1) ? 240.0f : 40.0f, (i & 2) ? 30.0f : -10.0f,
                      (i & 4) ? 25.0f : 5.0f);
    const glm::vec2 sp = ui::WorldToScreen(state, p);
    lo = glm::min(lo, sp);
    hi = glm::max(hi, sp);
  }
  INFO("box on screen " << lo.x << "," << lo.y << " .. " << hi.x << "," << hi.y
                        << "; free rect " << expect.x << "," << expect.y
                        << " .. " << expect.z << "," << expect.w);
  CHECK(lo.x >= expect.x - 0.5f);
  CHECK(lo.y >= expect.y - 0.5f);
  CHECK(hi.x <= expect.z + 0.5f);
  CHECK(hi.y <= expect.w + 0.5f);
  // ...and FILLS it: shrinking the model would pass the checks above. The
  // limiting dimension spans the rect less the 5% margin.
  const float fillX = (hi.x - lo.x) / (expect.z - expect.x);
  const float fillY = (hi.y - lo.y) / (expect.w - expect.y);
  CHECK(std::max(fillX, fillY) > 0.9f);
  // Centred in it, not merely inside it.
  CHECK_THAT((lo.x + hi.x) * 0.5f, WithinAbs((expect.x + expect.z) * 0.5f,
                                             0.02f * (expect.z - expect.x)));
  CHECK_THAT((lo.y + hi.y) * 0.5f, WithinAbs((expect.y + expect.w) * 0.5f,
                                             0.02f * (expect.w - expect.y)));
}

// Feature-tree rows must differ by more than colour.
//
// The four states a row can be in — failed, warned, suppressed, rolled past —
// were red, amber, dimmed and dimmed. Red against amber is the pair
// red-green colour blindness confuses, and the last two were not
// distinguishable by anyone: same colour, different meaning, with only a
// hover tooltip to tell them apart. This is the U5 "badges beyond colour"
// item, and it is a legibility floor rather than a polish nicety.
//
// The glyph is drawn to a window draw list, which no GUI test can address —
// but the CHOICE is the logic, and precedence between four states is the part
// that can quietly go wrong.
TEST_CASE("feature tree rows carry a badge, not just a colour",
          "[actions][overlay]") {
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  AddBox(doc, glm::vec3(0.0f), 10, 10, 10);
  doc.Regenerate();
  Feature* f = doc.GetFeature(0);
  REQUIRE(f != nullptr);

  SECTION("a healthy row has no badge") {
    CHECK(ui::FeatureRowBadge(*f, false, f->IsSuppressed()) == nullptr);
  }

  SECTION("every state has one, and they are all different") {
    const char* rolled = ui::FeatureRowBadge(*f, true, f->IsSuppressed());
    f->SetSuppressed(true);
    const char* supp = ui::FeatureRowBadge(*f, false, f->IsSuppressed());
    f->SetSuppressed(false);
    f->SetError("boom");
    const char* err = ui::FeatureRowBadge(*f, false, f->IsSuppressed());
    f->SetError("");
    f->SetWarning("removed no material");
    const char* warn = ui::FeatureRowBadge(*f, false, f->IsSuppressed());

    for (const char* b : {rolled, supp, err, warn})
      CHECK(b != nullptr);
    // The whole point: four states, four DISTINCT glyphs. Suppressed and
    // rolled-past share a colour, so if they shared a glyph too the badge
    // would add nothing where it is needed most.
    const std::set<std::string> distinct{rolled, supp, err, warn};
    CHECK(distinct.size() == 4);
  }

  SECTION("a feature the active configuration suppresses is badged") {
    // The row follows what regeneration does, not the authored flag alone.
    Configuration& cfg = doc.AddConfiguration("Without");
    cfg.suppressedFeatures = {f->GetId()};
    doc.SetActiveConfiguration(cfg.id);
    CHECK_FALSE(f->IsSuppressed());
    CHECK(doc.EffectiveSuppressed(0));
    const char* supp =
        ui::FeatureRowBadge(*f, false, doc.EffectiveSuppressed(0));
    f->SetSuppressed(true);
    const char* own = ui::FeatureRowBadge(*f, false, true);
    CHECK(std::string(supp) == std::string(own));
  }

  SECTION("precedence matches the colour the row already gets") {
    // The panel dims a suppressed row whatever else is true of it, so the
    // badge must agree — two channels disagreeing about the same row is
    // worse than one channel saying too little.
    f->SetSuppressed(true);
    f->SetError("boom");
    const std::string suppressedAndBroken =
        ui::FeatureRowBadge(*f, false, f->IsSuppressed());
    f->SetError("");
    const std::string suppressedOnly =
        ui::FeatureRowBadge(*f, false, f->IsSuppressed());
    CHECK(suppressedAndBroken == suppressedOnly);
  }
}

// ---------------------------------------------------------------------------
// DuplicateDocument — the bottom tab bar's right-click Duplicate
//
// A duplicate is only useful if it is INDEPENDENT (editing the copy leaves the
// original alone) while what it POINTS AT is not: a copied assembly places the
// same parts, not forked ones. Both halves are checked here; the click path
// that reaches this function is a GUI test.
// ---------------------------------------------------------------------------

TEST_CASE("a duplicated part is an independent copy of the original",
          "[actions][tabs][duplicate]") {
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0.0f), 10, 20, 30);
  state.document->SetParameter("w", "10");
  const uint64_t sourceId = state.parts[state.activePart].id;

  const size_t copy = ui::DuplicateDocument(state, 0);
  REQUIRE(copy == 1);
  REQUIRE(state.parts.size() == 2);
  CHECK(state.activePart == 1); // duplicating switches to the copy
  CHECK(state.parts[1].kind == ui::DocKind::Part);
  // A name of its own: the RPC refuses a duplicate name, and the name is the
  // document's directory on save.
  CHECK(state.parts[1].name == "Part 1 copy");
  CHECK(state.parts[1].id != sourceId);

  // Same recipe, same geometry, its own document.
  REQUIRE(state.document != nullptr);
  CHECK(state.document->FeatureCount() == 1);
  REQUIRE(state.document->GetBodies().size() == 1);
  CHECK(state.document->InstanceId() !=
        state.parts[0].doc->InstanceId()); // the original is stashed now
  CHECK(state.document->FindParameter("w") != nullptr);

  // Independent: an edit to the copy does not reach the original.
  AddBox(*state.document, glm::vec3(50.0f), 5, 5, 5);
  CHECK(state.document->FeatureCount() == 2);
  CHECK(state.parts[0].doc->FeatureCount() == 1);
  // ...and its undo stack is its own, and empty: undoing here must not undo
  // edits that were made to the other document.
  REQUIRE(state.commands != nullptr);
  CHECK_FALSE(state.commands->CanUndo());

  // A second copy cannot take the first one's name either.
  REQUIRE(ui::DuplicateDocument(state, 0) == 2);
  CHECK(state.parts[2].name == "Part 1 copy 2");
}

TEST_CASE("a duplicated assembly places the same parts",
          "[actions][tabs][duplicate][assembly]") {
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0.0f), 10, 10, 10);
  const uint64_t partId = state.parts[state.activePart].id;

  ui::AddAssembly(state, "Asm");
  Occurrence occ;
  occ.partId = partId;
  occ.name = "a";
  state.assembly->AddOccurrence(occ);
  const size_t asmIndex = static_cast<size_t>(state.activePart);

  const size_t copy = ui::DuplicateDocument(state, asmIndex);
  REQUIRE(copy == 2);
  CHECK(state.parts[copy].kind == ui::DocKind::Assembly);
  CHECK(state.parts[copy].name == "Asm copy");
  REQUIRE(state.assembly != nullptr);
  REQUIRE(state.assembly->OccurrenceCount() == 1);
  // The point: the copy places the ORIGINAL part. Duplicating an assembly
  // copies the arrangement; it does not fork the parts arranged in it.
  CHECK(state.assembly->GetOccurrences()[0].partId == partId);

  // And adding to the copy leaves the original assembly alone.
  state.assembly->AddOccurrence(occ);
  CHECK(state.assembly->OccurrenceCount() == 2);
  REQUIRE(state.parts[asmIndex].assembly != nullptr);
  CHECK(state.parts[asmIndex].assembly->OccurrenceCount() == 1);
}

// The tab menu offers "Duplicate job"; the copy used to be a job tab holding
// no job, which the next save or switch dereferenced.
TEST_CASE("a duplicated job is a job of its own with the same setups",
          "[actions][tabs][duplicate][cam]") {
  ui::AppState state = MakeHeadlessState();
  ui::AddJob(state, "Job");
  state.job->AddSetup("Op 10");
  const size_t jobIndex = static_cast<size_t>(state.activePart);

  const size_t copy = ui::DuplicateDocument(state, jobIndex);
  REQUIRE(copy == jobIndex + 1);
  CHECK(state.parts[copy].kind == ui::DocKind::Job);
  CHECK(state.parts[copy].name == "Job copy");
  REQUIRE(state.job != nullptr); // the copy is the active tab, and a job
  REQUIRE(state.job->SetupCount() == 1);
  CHECK(state.job->GetSetups()[0].name == "Op 10");

  // Independent: a setup added to the copy does not reach the original.
  state.job->AddSetup("Op 20");
  REQUIRE(state.parts[jobIndex].job != nullptr);
  CHECK(state.parts[jobIndex].job->SetupCount() == 1);
}

TEST_CASE("a duplicated drawing draws the same source document",
          "[actions][tabs][duplicate][drawing]") {
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0.0f), 10, 10, 10);
  const uint64_t partId = state.parts[state.activePart].id;

  ui::AddDrawing(state, "Sheet");
  DrawingView view;
  view.sourceDocId = partId;
  view.scale = 0.5;
  state.drawing->AddView(view);
  const size_t sheetIndex = static_cast<size_t>(state.activePart);

  const size_t copy = ui::DuplicateDocument(state, sheetIndex);
  REQUIRE(copy == 2);
  CHECK(state.parts[copy].kind == ui::DocKind::Drawing);
  CHECK(state.parts[copy].name == "Sheet copy");
  REQUIRE(state.drawing != nullptr);
  REQUIRE(state.drawing->ViewCount() == 1);
  // Views reference their source by stable document id, so the copy draws the
  // same part — it does not draw the drawing it was copied from.
  CHECK(state.drawing->GetViews()[0].sourceDocId == partId);
  CHECK(state.drawing->GetViews()[0].scale == 0.5);
}

TEST_CASE("duplicating a tab you are not looking at copies that tab",
          "[actions][tabs][duplicate]") {
  // The active tab's document lives in AppState and every other one in its
  // slot — the copy has to come from the right place either way.
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0.0f), 10, 10, 10);
  ui::MoveToFolder(state, 0, "Imported");

  ui::AddPart(state, "Part 2"); // now active; Part 1 is stashed
  REQUIRE(state.activePart == 1);
  REQUIRE(state.document->FeatureCount() == 0);

  const size_t copy = ui::DuplicateDocument(state, 0);
  REQUIRE(copy == 2);
  CHECK(state.parts[copy].name == "Part 1 copy");
  REQUIRE(state.document != nullptr);
  CHECK(state.document->FeatureCount() == 1); // Part 1's box, not Part 2's none
  // A copy lands in its original's folder rather than loose on the bar.
  CHECK(state.parts[copy].folder == "Imported");
}

TEST_CASE("A fastener is one part per spec, placed in an assembly",
          "[actions][parts]") {
  // The architectural claims of
  // docs/parts/README.md#the-model-a-fastener-is-a-part-placed-as-an-occurrence:
  // if part-per-spec is the wrong shape it is cheap to discover with one
  // fastener type and expensive with twenty.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  // A part tab REFUSES, and not for tidiness: CAM generates over the active
  // part's bodies, so a screw there would be machined.
  std::string error;
  CHECK(ui::AddFastener(state, "iso4762def", "M6", 20.0, "hex", glm::vec3(0.0f),
                        glm::quat(1, 0, 0, 0), &error) == 0);
  INFO(error);
  CHECK(error.find("ASSEMBLY") != std::string::npos);

  const size_t asmTab = ui::AddAssembly(state, "Joint");
  ui::SetActivePart(state, asmTab);
  REQUIRE(state.assembly != nullptr);

  // Eight of one spec and one of another: NINE occurrences, TWO parts.
  for (int i = 0; i < 8; i++) {
    error.clear();
    const uint64_t id =
        ui::AddFastener(state, "iso4762def", "M6", 20.0, "hex",
                        glm::vec3(static_cast<float>(i) * 12.0f, 0.0f, 0.0f),
                        glm::quat(1, 0, 0, 0), &error);
    INFO(error);
    CHECK(id != 0);
  }
  CHECK(ui::AddFastener(state, "iso4762def", "M8", 30.0, "hex", glm::vec3(0.0f),
                        glm::quat(1, 0, 0, 0), &error) != 0);
  CHECK(state.assembly->OccurrenceCount() == 9);

  size_t generated = 0;
  for (const ui::PartSlot& slot : state.parts)
    if (slot.folder == ui::kStandardPartsFolder)
      generated++;
  // Two, not nine: the eight identical screws share one document, which is
  // what makes `bom` aggregate them without knowing anything about fasteners,
  // and what keeps a project from growing a tab per screw.
  CHECK(generated == 2);
  CHECK(ui::PartIdByName(state, "ISO 4762 M6x20") != 0);
  CHECK(ui::PartIdByName(state, "ISO 4762 M8x30") != 0);

  // Placing one did not leave the caller on some other tab. A tab switch
  // nobody asked for reads as a bug, and the importer's own pattern switches
  // twice on the way through.
  CHECK(state.assembly != nullptr);
  CHECK(state.activePart == static_cast<int>(asmTab));

  // The refusal reaches through the placement layer intact, and no half-made
  // part is left behind when it fires.
  const size_t partsBefore = state.parts.size();
  error.clear();
  CHECK(ui::AddFastener(state, "iso4762def", "M7", 20.0, "hex", glm::vec3(0.0f),
                        glm::quat(1, 0, 0, 0), &error) == 0);
  INFO(error);
  CHECK(error.find("M6 and M8") != std::string::npos);
  CHECK(state.parts.size() == partsBefore);
}

namespace {

// A plate with a bore down its Z axis, as its own part slot. `boreDepth` < 0
// drills through; `boreX` offsets the hole so a stack can be misaligned.
struct DrilledPlate {
  uint64_t partId = 0;
  ElementRef topRim;
  ElementRef bottomRim; // the far face's rim, for a second pick
};

DrilledPlate MakePlate(ui::AppState& state, const std::string& name,
                       double thickness, double boreDia, double boreDepth,
                       double boreX) {
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<BoxFeature>(
      name, glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, thickness));
  const double z0 = boreDepth < 0.0 ? -1.0 : thickness - boreDepth;
  const double h = boreDepth < 0.0 ? thickness + 2.0 : boreDepth + 0.001;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Bore",
      glm::vec3(static_cast<float>(boreX), 0.0f, static_cast<float>(z0)),
      glm::vec3(0, 0, 1), boreDia / 2, h));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Drill", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
      BooleanOp::Subtract));

  DrilledPlate out;
  out.partId = state.parts[tab].id;
  // The rim is the highest circular edge: the one a head would sit on. The
  // LOWEST is the far face's, which is what a second pick names.
  const Body& body = doc.GetBodies().front();
  double best = -1e9;
  double worst = 1e9;
  // edgeNames, not names: faces and edges have separate index spaces, and
  // DescribeEdgeAt on a face index is a different edge or none.
  for (const auto& [index, mapped] : body.elementMap.edgeNames) {
    const std::optional<Measure::EdgeInfo> edge =
        Measure::DescribeEdgeAt(body, index);
    if (!edge || edge->kind != "circle")
      continue;
    if (edge->midpoint.z > best) {
      best = edge->midpoint.z;
      out.topRim = ElementRef{body.createdBy, mapped};
    }
    if (edge->midpoint.z < worst) {
      worst = edge->midpoint.z;
      out.bottomRim = ElementRef{body.createdBy, mapped};
    }
  }
  return out;
}

// A plate with SEVERAL holes through it, and the top rim of each in the order
// the bores were asked for. MakePlate's single bore cannot say what a second
// bolt between the same two parts should do, which is the whole question a
// mate-per-joint rule has to answer.
std::vector<ElementRef> MakeMultiBorePlate(ui::AppState& state,
                                           const std::string& name,
                                           double thickness, double boreDia,
                                           const std::vector<double>& boreXs) {
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<BoxFeature>(
      name, glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, thickness));
  uint64_t solid = doc.GetFeature(0)->GetId();
  for (size_t i = 0; i < boreXs.size(); i++) {
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Bore " + std::to_string(i),
        glm::vec3(static_cast<float>(boreXs[i]), 0.0f, -1.0f),
        glm::vec3(0, 0, 1), boreDia / 2, thickness + 2.0));
    const uint64_t bore = doc.GetFeatures().back()->GetId();
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Drill " + std::to_string(i), solid, bore, BooleanOp::Subtract));
    solid = doc.GetFeatures().back()->GetId();
  }

  std::vector<ElementRef> rims(boreXs.size());
  std::vector<double> best(boreXs.size(), -1e9);
  const Body& body = doc.GetBodies().front();
  for (const auto& [index, mapped] : body.elementMap.edgeNames) {
    const std::optional<Measure::EdgeInfo> edge =
        Measure::DescribeEdgeAt(body, index);
    if (!edge || edge->kind != "circle")
      continue;
    const std::optional<glm::vec3> centre =
        Measure::CentreOf(doc.GetBodies(), ElementRef{body.createdBy, mapped});
    if (!centre)
      continue;
    for (size_t i = 0; i < boreXs.size(); i++) {
      if (std::abs(centre->x - boreXs[i]) > 1e-3)
        continue;
      if (centre->z > best[i]) {
        best[i] = centre->z;
        rims[i] = ElementRef{body.createdBy, mapped};
      }
    }
  }
  return rims;
}

} // namespace

TEST_CASE("Deleting a placed part refuses with a reason, and says where",
          "[actions]") {
  // Reported from use 2026-09-01: right-clicking a tab and choosing Delete
  // did nothing. DeletePart was already refusing correctly — a part placed in
  // an assembly cannot go without leaving a dangling reference — but the menu
  // item was enabled whenever more than one tab existed and threw both the
  // `false` and the reason away. On any real project every part is placed in
  // something, so Delete never worked and never said why.
  //
  // The reason is now computed BEFORE the item is offered, which is what lets
  // the menu disable it and put the explanation on it.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const size_t plate = ui::AddPart(state, "Plate");
  ui::SetActivePart(state, plate);
  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::vec3(0.0f), 10.0, 10.0, 10.0));
  const size_t spare = ui::AddPart(state, "Spare");

  // Unplaced: deletable, and the menu is told so with an empty reason.
  CHECK(ui::WhyPartUndeletable(state, spare).empty());

  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = state.parts[plate].id;
  occ.name = "Plate";
  state.assembly->AddOccurrence(occ);

  const std::string why = ui::WhyPartUndeletable(state, plate);
  INFO(why);
  CHECK_FALSE(why.empty());
  CHECK(why.find("Rig") != std::string::npos);         // WHERE it is placed
  CHECK(why.find("right-click") != std::string::npos); // and what to do
  // The refusal and the action agree — the menu cannot offer what the action
  // would reject, which is the whole point of asking first.
  std::string fromAction;
  CHECK_FALSE(ui::DeletePart(state, plate, &fromAction));
  CHECK(fromAction == why);

  // Remove the occurrence and it becomes deletable, through the same call
  // the row's context menu makes.
  state.assembly->RemoveOccurrence(state.assembly->GetOccurrences().front().id);
  CHECK(ui::WhyPartUndeletable(state, plate).empty());
  CHECK(ui::DeletePart(state, plate, nullptr));
}

TEST_CASE("A circular edge that is the end of a solid is not a hole",
          "[actions][parts]") {
  // From the dock (docs/parts/README.md#deriving-a-fastener-from-a-hole): a
  // 49-part assembly whose every circular edge was the end cap of a SOLID — a
  // roller axle, a ladder rung, a hinge pin, a mooring eye. Not one hole. The
  // verb takes any circular edge as a rim, so all of them were pickable, and
  // the refusal a person got talked about plates and reaching past things and
  // never once said "that is a solid, not a hole".
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  // A plate with a PIN standing on it, rather than a bore through it.
  const size_t tab = ui::AddPart(state, "Axle");
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<BoxFeature>(
      "Plate", glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 10.0));
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::vec3(0.0f, 0.0f, 10.0f), glm::vec3(0, 0, 1), 3.3, 40.0));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Weld", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
      BooleanOp::Union));

  // The pin's free end: a circle of exactly the diameter an M6 clearance hole
  // would be, so the size lookup happily agrees it is one.
  const Body& body = doc.GetBodies().front();
  ElementRef tip;
  double best = -1e9;
  for (const auto& [index, mapped] : body.elementMap.edgeNames) {
    const std::optional<Measure::EdgeInfo> edge =
        Measure::DescribeEdgeAt(body, index);
    if (!edge || edge->kind != "circle")
      continue;
    if (edge->midpoint.z > best) {
      best = edge->midpoint.z;
      tip = ElementRef{body.createdBy, mapped};
    }
  }
  REQUIRE(tip.IsSet());

  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = state.parts[tab].id;
  occ.name = "Axle";
  const uint64_t id = state.assembly->AddOccurrence(occ);

  ui::FastenerRequest dry;
  dry.dryRun = true;
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{id, tip}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("end of a SOLID") != std::string::npos);
  CHECK(fit.why.find("Axle") != std::string::npos);
  // And not "-0 mm out", which is what the old message measured it at.
  CHECK(fit.why.find("-0 mm") == std::string::npos);
}

TEST_CASE("A rim split into arcs is still the rim", "[actions][parts]") {
  // From the PES-on-OM615 dogfood: the caller picked a circular edge, and
  // was told to "pick the RIM ... a cylindrical face has an axis but no
  // direction". It WAS the rim — split into arcs by the faces round it, so
  // the edge picked was an arc and not a circle. Here the seat face was two
  // coplanar faces (two blocks fused side by side) before the hole was cut
  // across the seam between them.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const auto plate = [&](const std::string& name, bool groove) {
    const size_t tab = ui::AddPart(state, name);
    ui::SetActivePart(state, tab);
    Document& doc = *state.document;
    doc.AddFeature(std::make_unique<BoxFeature>(
        "West", glm::vec3(-30.0f, -30.0f, 0.0f), 30.0, 60.0, 12.0));
    doc.AddFeature(std::make_unique<BoxFeature>(
        "East", glm::vec3(0.0f, -30.0f, 0.0f), 30.0, 60.0, 12.0));
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Join", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
        BooleanOp::Union));
    uint64_t solid = doc.GetFeatures().back()->GetId();
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Bore", glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(0, 0, 1), 3.3, 14.0));
    doc.AddFeature(std::make_unique<BooleanFeature>(
        "Drill", solid, doc.GetFeatures().back()->GetId(),
        BooleanOp::Subtract));
    solid = doc.GetFeatures().back()->GetId();
    if (groove) {
      // A groove across the seat, through the rim: what is left of it
      // does not go all the way round.
      doc.AddFeature(std::make_unique<BoxFeature>(
          "Groove tool", glm::vec3(-1.0f, -30.0f, 10.0f), 2.0, 60.0, 3.0));
      doc.AddFeature(std::make_unique<BooleanFeature>(
          "Groove", solid, doc.GetFeatures().back()->GetId(),
          BooleanOp::Subtract));
    }
    REQUIRE(doc.Regenerate());
    // The highest ARC of radius 3.3: a piece of the rim, not all of it.
    const Body& body = doc.GetBodies().front();
    ElementRef piece;
    double best = -1e9;
    int circles = 0;
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const std::optional<Measure::EdgeInfo> edge =
          Measure::DescribeEdgeAt(body, index);
      if (!edge || !edge->hasRadius || std::abs(edge->radius - 3.3) > 1e-6)
        continue;
      if (edge->kind == "circle" && edge->midpoint.z > 9.0)
        circles++;
      if (edge->kind == "arc" && edge->midpoint.z > best) {
        best = edge->midpoint.z;
        piece = ElementRef{body.createdBy, mapped};
      }
    }
    // The case is only worth anything if the rim really IS in pieces.
    REQUIRE(circles == 0);
    REQUIRE(piece.IsSet());
    return std::pair{state.parts[tab].id, piece};
  };
  const auto [splitId, splitArc] = plate("Split seat", false);
  const auto [grooveId, grooveArc] = plate("Grooved seat", true);

  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  const auto place = [&](uint64_t partId, float x) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = "Plate";
    occ.position = glm::vec3(x, 0.0f, 0.0f);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t splitOcc = place(splitId, 0.0f);
  const uint64_t grooveOcc = place(grooveId, 200.0f);

  ui::FastenerRequest req;
  req.dryRun = true;
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{splitOcc, splitArc}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  // Fitted to the whole circle: an M6 by its 6.6 mm clearance, through the
  // 12 mm plate — which an arc's own centroid would have got wrong.
  CHECK(fit.size == "M6");
  CHECK_THAT(fit.grip, WithinAbs(12.0, 1e-3));

  // Arcs that do not close the circle are refused, in those terms.
  fit = ui::FitFastenerToHole(state, ui::RimPick{grooveOcc, grooveArc}, req);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  // Three arcs: the seam splits one of the two the groove leaves. What they
  // cover is the circle less the groove's two chords, 2 x 2 asin(1/3.3).
  CHECK(fit.why.find("this rim is 3 arcs covering 289.4°") !=
        std::string::npos);
  CHECK(fit.why.find("all the way round") != std::string::npos);
}

TEST_CASE("A second pick says where the joint ends", "[actions][parts]") {
  // docs/parts/README.md#deriving-a-fastener-from-a-hole, the second pick. The
  // stack the axis passes through IS the joint — until the axis carries on into
  // something the fastener is not clamping, and then a screw sized to span
  // the lot is twice as long as it should be and looks entirely reasonable.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  // Two flanges to bolt together, and a BOSS further down the same axis that
  // the bolt has no business reaching.
  const DrilledPlate front = MakePlate(state, "Front", 12.0, 6.6, -1.0, 0.0);
  const DrilledPlate rear = MakePlate(state, "Rear", 12.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Boss", 40.0, 6.6, -1.0, 0.0);

  ui::SetActivePart(state, ui::AddAssembly(state, "Housing"));
  const auto place = [&](const char* part, float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t frontOcc = place("Front", 0.0f); // z 0..12
  const uint64_t rearOcc = place("Rear", -12.0f); // z -12..0
  place("Boss", -52.0f);                          // z -52..-12

  ui::FastenerRequest req;
  req.dryRun = true;

  // Without the second pick it spans everything on the axis — both flanges
  // AND the boss behind them — and here that is not merely oversized, it is
  // unbuildable: 64 mm is past the longest M6 anybody makes. Which is a
  // sharper argument for the second pick than "the screw is a bit long".
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{frontOcc, front.topRim}, req);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("no nominal length reaches 64") != std::string::npos);
  CHECK(fit.why.find("Boss 40") !=
        std::string::npos); // it says what it spanned

  // With it, the joint ends at the rear flange's far face — and everything
  // between the two picks is still traversed, so the summary still names
  // both flanges.
  req.farEnd = ui::RimPick{rearOcc, rear.bottomRim};
  fit = ui::FitFastenerToHole(state, ui::RimPick{frontOcc, front.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.grip, WithinAbs(24.0, 1e-3)); // the two flanges only
  CHECK(fit.summary.find("Front") != std::string::npos);
  CHECK(fit.summary.find("Rear") != std::string::npos);
  // The summary must agree with the grip beside it. Found on a real casing:
  // it kept listing the part past the cut, so "grip 65: ... DE rib 30 ..."
  // showed numbers totalling 95 — the decomposition is the product, and one
  // that does not add up is worse than none.
  const std::string listed = fit.summary.substr(0, fit.summary.find(';'));
  CHECK(listed.find("Boss") == std::string::npos);
  // But the axis DOES carry on, and saying into what is the confirmation
  // that the second pick did what you meant.
  CHECK(fit.summary.find("carries on into Boss") != std::string::npos);
  // 24 is a length an M6 is made in; 64 would have been a 65.
  CHECK_THAT(fit.length, WithinAbs(25.0, 1e-9));

  // A far end that is not on the axis is a mis-pick, and says which.
  const DrilledPlate off = MakePlate(state, "Off", 10.0, 6.6, -1.0, 25.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Skew rig"));
  const uint64_t f2 = place("Front", 0.0f);
  const uint64_t offOcc = place("Off", -30.0f);
  ui::FastenerRequest bad;
  bad.dryRun = true;
  bad.farEnd = ui::RimPick{offOcc, off.topRim};
  fit = ui::FitFastenerToHole(state, ui::RimPick{f2, front.topRim}, bad);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("off this hole's axis") != std::string::npos);

  // And one on the head's side of the rim: it names where the fastener
  // STOPS, which has to be past where it starts.
  ui::FastenerRequest backwards;
  backwards.dryRun = true;
  backwards.farEnd = ui::RimPick{f2, front.topRim};
  fit = ui::FitFastenerToHole(state, ui::RimPick{f2, front.topRim}, backwards);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("head's side") != std::string::npos);
}

TEST_CASE("An ISO 273 hole and an ISO 4014 length fit through the pipeline",
          "[actions][parts][fastener]") {
  // Two table errors the FS car's bolts found. A 13.5 mm hole is ISO 273's
  // M12 medium (normal) clearance, which the vendored table read as no
  // clearance at all (its M12 was 13 / 14 / 15). And an M20 ISO 4014 is made
  // to 200 mm, which the fit could not reach while 4014 was sized from ISO
  // 4017's lengths (its M20 stops at 160).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const DrilledPlate twelve =
      MakePlate(state, "M12 plate", 20.0, 13.5, -1.0, 0.0);
  const DrilledPlate thick =
      MakePlate(state, "M20 plate", 50.0, 22.0, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  const auto place = [&](const char* part, float x, float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(x, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t m12 = place("M12 plate", 0.0f, 0.0f);
  ui::FastenerRequest req;
  req.dryRun = true;
  req.nut = "iso4032";
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{m12, twelve.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.size == "M12");
  CHECK(fit.clearance == "Normal");

  // Three 50 mm plates and an ISO 4032 M20 nut (18): 168 mm, an M20x180.
  const uint64_t top = place("M20 plate", 200.0f, 100.0f);
  place("M20 plate", 200.0f, 50.0f);
  place("M20 plate", 200.0f, 0.0f);
  req.standard = "iso4014";
  fit = ui::FitFastenerToHole(state, ui::RimPick{top, thick.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.size == "M20");
  CHECK_THAT(fit.grip, WithinAbs(168.0, 1e-3));
  CHECK(fit.length == 180.0);
  // Placed, it is the part a purchase order names.
  req.dryRun = false;
  fit = ui::FitFastenerToHole(state, ui::RimPick{top, thick.topRim}, req);
  REQUIRE(fit.ok);
  CHECK(ui::PartIdByName(state, "ISO 4014 M20x180") != 0);
}

TEST_CASE("An inch clearance hole is fitted with an inch joint",
          "[actions][parts][fastener]") {
  // Keizer's rim shells are drilled 0.281 in (the 9/32 drill, ASME
  // B18.2.8's 1/4 in normal clearance) through two 0.125 in flanges either
  // side of a 0.5 in clamp ring. That is a 1/4 in bolt's hole, and the fit
  // refused every inch screw, so the car bolted it with an M6.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const double hole = 0.281 * 25.4;
  const DrilledPlate outer =
      MakePlate(state, "Outer shell", 3.175, hole, -1.0, 0.0);
  MakePlate(state, "Centre", 12.7, hole, -1.0, 0.0);
  MakePlate(state, "Inner shell", 3.175, hole, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Wheel"));
  const auto place = [&](const char* part, double z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(0.0f, 0.0f, static_cast<float>(z));
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t shell = place("Outer shell", 12.7 + 3.175);
  place("Centre", 3.175);
  place("Inner shell", 0.0);

  // A metric screw in it is refused saying what the hole IS for.
  ui::FastenerRequest req;
  req.dryRun = true;
  req.nut = "iso4032";
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{shell, outer.topRim}, req);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("1/4 in Normal") != std::string::npos);
  CHECK(fit.why.find("asme_b18_3") != std::string::npos);
  // An inch screw with a metric nut is refused by name.
  req.standard = "asme_b18_3";
  fit = ui::FitFastenerToHole(state, ui::RimPick{shell, outer.topRim}, req);
  CHECK_FALSE(fit.ok);
  CHECK(fit.why.find("asme_b18_2_2") != std::string::npos);

  // The inch joint: 19.05 mm of flanges and ring and a 7/32 in nut, 24.6
  // mm, snapped up to a 1 in screw.
  req.nut = "asme_b18_2_2";
  fit = ui::FitFastenerToHole(state, ui::RimPick{shell, outer.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.size == "1/4-20");
  CHECK(fit.clearance == "Normal");
  CHECK_THAT(fit.grip, WithinAbs(19.05 + 0.21875 * 25.4, 1e-3));
  CHECK_THAT(fit.length, WithinAbs(25.4, 1e-9));
  CHECK(fit.summary.rfind("1/4-20 x 1 ", 0) == 0);

  req.dryRun = false;
  fit = ui::FitFastenerToHole(state, ui::RimPick{shell, outer.topRim}, req);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.parts.size() == 2);
  CHECK(fit.parts[0] == "ASME B18.3 1/4-20 x 1");
  CHECK(fit.parts[1] == "ASME B18.2.2 1/4-20");
  CHECK(ui::PartIdByName(state, "ASME B18.2.2 1/4-20") != 0);
  // The nut is built and is the standard's: 7/16 in across flats.
  const Document* nut =
      ui::PartDocById(state, ui::PartIdByName(state, "ASME B18.2.2 1/4-20"));
  REQUIRE(nut != nullptr);
  REQUIRE_FALSE(nut->GetBodies().empty());
  Bnd_Box box;
  BRepBndLib::Add(nut->GetBodies().front().shape.GetShape(), box);
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  CHECK_THAT(z1 - z0, WithinAbs(0.21875 * 25.4, 0.01));
  CHECK(std::min(x1 - x0, y1 - y0) >= 0.4375 * 25.4 - 0.01);
}

TEST_CASE("A hole's rim under a fastener is not an exposed edge",
          "[actions][parts][fastener]") {
  // min_radius reads 0 at a drilled hole's sharp rim, and a screw head
  // pressed on it hides that rim from any hand. A part cannot know what
  // covers it; the assembly that seats the screw does (`covered_in`).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const size_t tab = ui::AddPart(state, "Disc");
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  // A disc with both outer edges rounded 2 mm: its only sharp edges are
  // the hole's rims.
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Disc", glm::vec3(0.0f), glm::vec3(0, 0, 1), 25.0, 10.0));
  REQUIRE(doc.Regenerate());
  std::vector<ElementRef> outerEdges;
  {
    const Body& body = doc.GetBodies().front();
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const auto edge = Measure::DescribeEdgeAt(body, index);
      if (edge && edge->hasRadius && std::abs(edge->radius - 25.0) < 1e-6)
        outerEdges.push_back(ElementRef{body.createdBy, mapped});
    }
  }
  REQUIRE(outerEdges.size() == 2);
  doc.AddFeature(
      std::make_unique<FilletFeature>("Round", std::move(outerEdges), 2.0));
  // A fillet rounds the body in place: it is still the disc's.
  const uint64_t rounded = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::vec3(0.0f, 0.0f, -1.0f), glm::vec3(0, 0, 1), 3.3, 12.0));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Drill", rounded, doc.GetFeatures().back()->GetId(),
      BooleanOp::Subtract));
  REQUIRE(doc.Regenerate());
  const Body& body = doc.GetBodies().front();
  ElementRef rim;
  double best = -1e9;
  for (const auto& [index, mapped] : body.elementMap.edgeNames) {
    const auto edge = Measure::DescribeEdgeAt(body, index);
    if (edge && edge->kind == "circle" && edge->hasRadius &&
        std::abs(edge->radius - 3.3) < 1e-6 && edge->midpoint.z > best) {
      best = edge->midpoint.z;
      rim = ElementRef{body.createdBy, mapped};
    }
  }
  REQUIRE(rim.IsSet());
  const uint64_t discId = state.parts[tab].id;
  const nlohmann::json all = nlohmann::json::object();
  const partmeasure::RadiusReading bare = partmeasure::MinRadius(doc, all);
  CHECK(bare.value == 0.0); // the rims

  const size_t asmTab = ui::AddAssembly(state, "Joint");
  ui::SetActivePart(state, asmTab);
  Occurrence occ;
  occ.partId = discId;
  occ.name = "Disc";
  const uint64_t disc = state.assembly->AddOccurrence(occ);

  // No fastener yet: nothing is covered.
  const Document& part = *ui::PartDocById(state, discId);
  size_t fasteners = 99;
  auto covers =
      ui::FastenerCoversOn(state, *state.assembly, discId, &fasteners);
  CHECK(fasteners == 0);
  CHECK(partmeasure::MinRadius(part, all, &covers).value == 0.0);

  // A screw (head on the top rim) and a nut (on the bottom one).
  ui::FastenerRequest req;
  req.nut = "iso4032";
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{disc, rim}, req);
  INFO(fit.why);
  REQUIRE(fit.ok);
  covers = ui::FastenerCoversOn(state, *state.assembly, discId, &fasteners);
  CHECK(fasteners == 2);
  const partmeasure::RadiusReading covered =
      partmeasure::MinRadius(part, all, &covers);
  INFO(covered.detail.dump());
  // What is left is the rounding, 2 mm, and both rims were counted out.
  CHECK_THAT(covered.value, WithinAbs(2.0, 1e-3));
  CHECK(covered.detail.at("covered_edges").get<size_t>() >= 2);

  // An assembly that does not place the part is refused, not read as "no
  // fastener".
  ui::SetActivePart(state, ui::AddAssembly(state, "Elsewhere"));
  REQUIRE(state.assembly != nullptr);
  CHECK_THROWS(ui::FastenerCoversOn(state, *state.assembly, discId, nullptr));
}

TEST_CASE("A far end on several placements is refused, not taken as the first",
          "[actions][parts]") {
  // An element name is unique within a PART, so several placements answer to
  // it — every part placed twice, and every part built the same way as
  // another. The RIM has always refused that and named them; the second pick
  // said it "resolved the same way" and took the first, which fitted a bolt
  // on a grill's right-hand cart side to the hole in its LEFT one, 624 mm
  // away, and only a disagreement about the axis gave it away
  // (docs/parts/README.md#deriving-a-fastener-from-a-hole).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate front = MakePlate(state, "Front", 12.0, 6.6, -1.0, 0.0);
  const DrilledPlate rear = MakePlate(state, "Rear", 12.0, 6.6, -1.0, 0.0);

  ui::SetActivePart(state, ui::AddAssembly(state, "Two of them"));
  const auto place = [&](const char* part, float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t frontOcc = place("Front", 0.0f); // z 0..12
  const uint64_t rearOcc = place("Rear", -12.0f); // z -12..0
  place("Rear", -40.0f); // the same part again, further down the axis

  ui::FastenerRequest req;
  req.dryRun = true;
  req.farEnd = ui::RimPick{0, rear.bottomRim}; // which Rear? which plate?
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{frontOcc, front.topRim}, req);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  // THREE, not two: Front is a different part that MakePlate built the same
  // way, so it answers to the name as well — which is the half of this
  // ambiguity that is easy to forget, and the reason the message lists them.
  CHECK(fit.why.find("3 placements") != std::string::npos);
  CHECK(fit.why.find("which occurrence") != std::string::npos);
  CHECK(fit.why.find("occurrence 2") != std::string::npos);
  CHECK(fit.why.find("occurrence 3") != std::string::npos);

  // Said which, it is the ordinary two-plate joint it always was.
  req.farEnd = ui::RimPick{rearOcc, rear.bottomRim};
  fit = ui::FitFastenerToHole(state, ui::RimPick{frontOcc, front.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.grip, WithinAbs(24.0, 1e-3));
}

TEST_CASE("A thread ends a joint the way a nut does",
          "[actions][parts][thread]") {
  // A screw into a tapped BOSS has no nut to end its joint, and its bore runs
  // out into open air rather than stopping on a floor. Re-derived from the
  // rim — which is all check_fasteners has — the stack carried on down the
  // axis into whatever was behind it, and two correct screws in a grill's lid
  // handle were reported as having "0 mm of thread" in a part they do not
  // touch (docs/parts/README.md#deriving-a-fastener-from-a-hole). The threads
  // were in the model the whole time; nothing read them.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate cover = MakePlate(state, "Cover", 3.0, 6.6, -1.0, 0.0);
  {
    const size_t tab = ui::AddPart(state, "Boss");
    ui::SetActivePart(state, tab);
    Document& doc = *state.document;
    doc.AddFeature(std::make_unique<BoxFeature>(
        "Boss", glm::vec3(-20.0f, -20.0f, 0.0f), 40.0, 40.0, 12.0));
    auto centre = std::make_unique<SketchFeature>(
        "Centre", SketchPlane(glm::vec3(0, 0, 12), glm::vec3(0, 0, 1),
                              glm::vec3(1, 0, 0)));
    centre->AddEntity(sketch::Point{{0, 0}, 1});
    doc.AddFeature(std::move(centre));
    auto hole = std::make_unique<HoleFeature>(
        "Tapping", doc.GetFeature(doc.FeatureCount() - 1)->GetId(),
        HoleKind::Simple, 5.0, 12.0);
    hole->through = true; // tapped right through, into open air below
    hole->fitThread = "M6";
    hole->fitKind = "tapped";
    doc.AddFeature(std::move(hole));
    doc.Regenerate();
    REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
    REQUIRE(doc.GetBodies()[0].threadRegions.size() == 1);
  }
  MakePlate(state, "Far", 10.0, 6.6, -1.0, 0.0);

  ui::SetActivePart(state, ui::AddAssembly(state, "Boss rig"));
  const auto place = [&](const char* part, float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t coverOcc = place("Cover", 0.0f); // z 0..3
  place("Boss", -12.0f);                          // z -12..0, tapped through
  place("Far", -40.0f);                           // z -40..-30, not in it

  ui::FastenerRequest req;
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{coverOcc, cover.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.blind); // held by the thread, not by anything beyond it
  CHECK_THAT(fit.grip, WithinAbs(15.0, 1e-3)); // the cover and the tapping
  // The joint is the cover and the boss; what the axis carries on into is
  // NAMED but not counted, as it is for a second pick.
  const std::string listed = fit.summary.substr(0, fit.summary.find(';'));
  CHECK(listed.find("Far") == std::string::npos);
  CHECK(fit.summary.find("carries on into Far") != std::string::npos);

  // And the check, which stores nothing and re-derives all of it, agrees.
  const ui::FastenerReport report = ui::CheckFasteners(state);
  for (const ui::FastenerCheck& finding : report.findings)
    INFO(finding.part << ": " << finding.why);
  CHECK(report.examined == 1);
  CHECK(report.findings.empty());

  // `occurrences` narrows it to the screws under the placements named
  // (docs/assemblies/README.md#mirroring-a-unit): the screw's own placement
  // judges it, the cover's (which holds no screw) judges none.
  std::set<uint64_t> screw;
  for (const Occurrence& o : state.assembly->GetOccurrences())
    if (o.name != "Cover" && o.name != "Boss" && o.name != "Far")
      screw.insert(o.id);
  REQUIRE(screw.size() == 1);
  CHECK(ui::CheckFasteners(state, &screw).examined == 1);
  const std::set<uint64_t> cover_only{coverOcc};
  CHECK(ui::CheckFasteners(state, &cover_only).examined == 0);
}

TEST_CASE("A thread that runs on into the next body of its part is one thread",
          "[actions][parts][thread][hole]") {
  // A tapped Hole drilled through one body of a part into the next (a hub's
  // bolting ring on its flange) threads the bore in both, one region a body.
  // The joint ended at the FIRST region's end: the ring's bottom face, which
  // is the flange's top, so the screw stopped exactly on the flange and
  // fit_fastener read "there is no hole on this axis in Hub" about the hole
  // it was threading into
  // (docs/parts/README.md#deriving-a-fastener-from-a-hole). And a hole
  // drilled exactly through the ring, its floor the flange's face, is a
  // blind hole in the hub, not "no hole".
  const double depth = GENERATE(10.0, 8.0); // into the flange; to its face
  INFO("drilled " << depth);
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate cover = MakePlate(state, "Cover", 3.0, 6.6, -1.0, 0.0);
  {
    const size_t tab = ui::AddPart(state, "Hub");
    ui::SetActivePart(state, tab);
    Document& doc = *state.document;
    const auto slab = [&](const char* name, float z, double t) {
      auto sk = std::make_unique<SketchFeature>(
          name, SketchPlane(glm::vec3(0, 0, z), glm::vec3(0, 0, 1),
                            glm::vec3(1, 0, 0)));
      sk->AddRectangle({-20, -20}, {20, 20});
      doc.AddFeature(std::move(sk));
      doc.AddFeature(std::make_unique<ExtrudeFeature>(
          name, doc.GetFeature(doc.FeatureCount() - 1)->GetId(), t,
          ExtrudeMode::NewBody));
    };
    slab("Flange", 0.0f, 4.0); // z 0..4
    slab("Ring", 4.0f, 8.0);   // z 4..12, its own body on the flange
    auto centre = std::make_unique<SketchFeature>(
        "Centre", SketchPlane(glm::vec3(0, 0, 12), glm::vec3(0, 0, 1),
                              glm::vec3(1, 0, 0)));
    centre->AddEntity(sketch::Point{{0, 0}, 1});
    doc.AddFeature(std::move(centre));
    auto hole = std::make_unique<HoleFeature>(
        "Tapping", doc.GetFeature(doc.FeatureCount() - 1)->GetId(),
        HoleKind::Simple, 5.0, depth);
    hole->fitThread = "M6";
    hole->fitKind = "tapped";
    hole->threadDepth = depth; // threaded to the floor
    hole->pointAngleDeg = 180.0;
    doc.AddFeature(std::move(hole));
    doc.Regenerate();
    INFO(doc.GetFeature(doc.FeatureCount() - 1)->GetError());
    REQUIRE(doc.GetFeature(doc.FeatureCount() - 1)->GetError().empty());
    REQUIRE(doc.GetBodies().size() == 2);
    // The ring's bore and, drilled into it, the flange's.
    CHECK(doc.GetBodies()[1].threadRegions.size() == 1);
    CHECK(doc.GetBodies()[0].threadRegions.size() == (depth > 8.0 ? 1 : 0));
  }

  ui::SetActivePart(state, ui::AddAssembly(state, "Hub rig"));
  const auto place = [&](const char* part, float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t coverOcc = place("Cover", 12.0f); // z 12..15
  place("Hub", 0.0f);

  ui::FastenerRequest req;
  req.dryRun = true;
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{coverOcc, cover.topRim}, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.blind);
  // The cover's 3 and the thread, down to the floor.
  CHECK_THAT(fit.grip, WithinAbs(3.0 + depth, 1e-3));

  // The check, which re-derives the joint, agrees with the screw it made.
  req.dryRun = false;
  REQUIRE(ui::FitFastenerToHole(state, ui::RimPick{coverOcc, cover.topRim}, req)
              .ok);
  const ui::FastenerReport report = ui::CheckFasteners(state);
  for (const ui::FastenerCheck& finding : report.findings)
    INFO(finding.part << ": " << finding.why);
  CHECK(report.examined == 1);
  CHECK(report.findings.empty());
}

TEST_CASE("A countersunk screw needs a countersunk hole", "[actions][parts]") {
  // F1 refused iso10642 outright: the rim you pick on a plain bore is the
  // bore's, so the head would end up inside solid material. Two things
  // shipped since dissolve that — hole-standards gives a hole a recorded
  // thread, and FindHoleForRef already matches a picked circle against the
  // COUNTERSINK radius as well as the bore — so the blanket refusal becomes
  // three real questions (docs/parts/README.md).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  // Read from the table rather than typed, so this tests against ISO 10642.
  std::string why;
  const auto dims = parts::Dimensions("iso10642", "M6", &why);
  INFO(why);
  REQUIRE(dims.has_value());
  const double headHeight = dims->at("csh_height");
  const double csDia = dims->at("csh_diam");

  const auto plate = [&](const char* name, HoleKind kind, double csDepth) {
    const size_t tab = ui::AddPart(state, name);
    ui::SetActivePart(state, tab);
    Document& doc = *state.document;
    doc.AddFeature(std::make_unique<BoxFeature>(
        name, glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 20.0));
    doc.AddFeature(std::make_unique<SketchFeature>(
        "Centre", SketchPlane(PlaneType::XY, glm::vec3(0.0f, 0.0f, 20.0f))));
    const uint64_t sketchId = doc.GetFeatures().back()->GetId();
    sketch::Point centre;
    centre.p = glm::vec2(0.0f, 0.0f);
    centre.id = 1;
    dynamic_cast<SketchFeature*>(doc.GetFeatures().back().get())
        ->entities.push_back(centre);
    auto hole =
        std::make_unique<HoleFeature>("Drill", sketchId, kind, 1.0, 25.0);
    hole->through = true;
    hole->fitThread = "M6";
    hole->fitKind = "normal";
    hole->csDiameter = csDia;
    hole->csDepth = csDepth;
    doc.AddFeature(std::move(hole));
    doc.Regenerate();
    return tab;
  };

  const auto rimOf = [&](size_t tab, double wantDia) {
    ui::SetActivePart(state, tab);
    const Body& body = state.document->GetBodies().front();
    ElementRef rim;
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const std::optional<Measure::EdgeInfo> edge =
          Measure::DescribeEdgeAt(body, index);
      if (!edge || edge->kind != "circle")
        continue;
      if (std::abs(edge->radius * 2.0 - wantDia) < 1e-3 &&
          edge->midpoint.z > 19.0)
        rim = ElementRef{body.createdBy, mapped};
    }
    return rim;
  };

  const auto rig = [&](const char* name, size_t tab) {
    ui::SetActivePart(state, ui::AddAssembly(state, name));
    Occurrence o;
    o.partId = state.parts[tab].id;
    o.name = name;
    return state.assembly->AddOccurrence(o);
  };

  ui::FastenerRequest csk;
  csk.standard = "iso10642";
  csk.dryRun = true;

  // 1. A plain bore: refused, naming what the hole has to be.
  const size_t plainTab = plate("Plain", HoleKind::Simple, 0.0);
  const ElementRef plainRim = rimOf(plainTab, 6.6);
  REQUIRE(plainRim.IsSet());
  const uint64_t plainOcc = rig("Plain rig", plainTab);
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{plainOcc, plainRim}, csk);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("COUNTERSUNK hole") != std::string::npos);

  // 2. Countersunk but too SHALLOW: the head would stand proud of a surface
  //    machined to swallow it, which is invisible at render distance.
  const size_t shallowTab = plate("Shallow", HoleKind::Countersink, 2.0);
  const ElementRef shallowRim = rimOf(shallowTab, csDia);
  REQUIRE(shallowRim.IsSet());
  const uint64_t shallowOcc = rig("Shallow rig", shallowTab);
  fit = ui::FitFastenerToHole(state, ui::RimPick{shallowOcc, shallowRim}, csk);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("stand proud") != std::string::npos);

  // 3. Deep enough: it fits.
  const size_t deepTab = plate("Deep", HoleKind::Countersink, headHeight + 0.5);
  const ElementRef deepRim = rimOf(deepTab, csDia);
  REQUIRE(deepRim.IsSet());
  const uint64_t deepOcc = rig("Deep rig", deepTab);
  fit = ui::FitFastenerToHole(state, ui::RimPick{deepOcc, deepRim}, csk);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK(fit.size == "M6");
  CHECK_THAT(fit.grip, WithinAbs(20.0, 1e-3)); // the plate, from its surface

  // And a washer under a countersunk head is refused: the head bears on the
  // cone, not on the surface.
  ui::FastenerRequest washered = csk;
  washered.washerUnderHead = true;
  fit = ui::FitFastenerToHole(state, ui::RimPick{deepOcc, deepRim}, washered);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("bears on the cone") != std::string::npos);
}

TEST_CASE("A bolt through two parts mates them", "[actions][parts][assembly]") {
  // Reported from use 2026-09-01, twice: "Did we not build the mate for the
  // fasteners?", then "I also don't see the mates in the mate list".
  //
  // The hardware WAS following its plate — attachment worked. What was
  // missing is the thing a bolt is actually for: it holds the two parts to
  // EACH OTHER. Rotating one bar was still legal, so the joint tore open with
  // the screw riding one half and the nut the other, and the place a person
  // looks to see what holds an assembly together was empty.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const std::vector<double> bores{-15.0, 15.0};
  const std::vector<ElementRef> topRims =
      MakeMultiBorePlate(state, "Top", 12.0, 6.6, bores);
  MakeMultiBorePlate(state, "Bottom", 26.0, 6.6, bores);
  REQUIRE(topRims.size() == 2);
  REQUIRE(topRims[0].IsSet());
  REQUIRE(topRims[1].IsSet());

  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t topOcc = place("Top", glm::vec3(0.0f));
  const uint64_t bottomOcc = place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));

  const auto occOf = [&](uint64_t id) { return state.assembly->FindById(id); };
  const auto worldOf = [&](uint64_t id) {
    return ui::OccurrenceMatrix(*occOf(id));
  };
  const glm::mat4 before = glm::inverse(worldOf(topOcc)) * worldOf(bottomOcc);

  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, topRims[0]}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.mates.size() == 1);
  REQUIRE(state.assembly->GetMates().size() == 1);

  // Placing a fastener must not MOVE anything. The mate records the pose the
  // parts are already in, so the solve that follows is a no-op — a mate that
  // "corrects" a person's placement is a mate that breaks the model it was
  // meant to record.
  CHECK(ui::SolveActiveAssembly(state) == 0);
  const glm::mat4 placedAt = glm::inverse(worldOf(topOcc)) * worldOf(bottomOcc);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK_THAT(placedAt[c][r], WithinAbs(before[c][r], 1e-3));

  // Now the point: move ONE bar and the other comes with it. Rotation as well
  // as translation, because a mate that only held the offset would have let
  // the joint twist, and twisting is exactly what the report showed.
  Occurrence* top = occOf(topOcc);
  top->position += glm::vec3(0.0f, 5.0f, 3.0f);
  top->orientation =
      glm::angleAxis(glm::radians(-21.432), glm::dvec3(0, 0, 1)) *
      top->orientation;
  CHECK(ui::SolveActiveAssembly(state) == 0);

  const glm::mat4 after = glm::inverse(worldOf(topOcc)) * worldOf(bottomOcc);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK_THAT(after[c][r], WithinAbs(before[c][r], 1e-3));

  // And the hardware rode along with its own half, so the joint is whole.
  const glm::vec3 axisAfter =
      glm::vec3(worldOf(topOcc) * glm::vec4(0, 0, 1, 0));
  const glm::vec3 screwToNut =
      occOf(fit.placed.front())->position - occOf(fit.placed.back())->position;
  CHECK_THAT(glm::length(glm::cross(glm::normalize(screwToNut), axisAfter)),
             WithinAbs(0.0, 1e-3));

  // A SECOND bolt between the same two parts gets its OWN mate, anchored at
  // its own hole — delete either bolt and the other still holds the joint,
  // which is what a bolt pattern means. It closes a loop, and A6 solves that
  // loop as redundant-but-consistent rather than erroring on it (which is
  // exactly why this used to add nothing).
  const ui::FastenerFit second =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, topRims[1]}, request);
  INFO(second.why);
  REQUIRE(second.ok);
  CHECK(second.mates.size() == 1);
  CHECK(state.assembly->GetMates().size() == 2);

  // The loop is REDUNDANT, not errored, and the second mate is the one that
  // says nothing new. Nothing moves: both mates record a pose the parts are
  // already in.
  const assembly::SolveReport bolted = ui::SolveActiveAssemblyReport(state);
  CHECK(bolted.erroredMates == 0);
  CHECK(bolted.loopMates == 1);
  CHECK(bolted.loopsClosed);
  CHECK(bolted.dof == 0);
  CHECK(bolted.redundantMates.size() == 1);
  CHECK(bolted.redundantMates.front() == second.mates.front());
  for (const Mate& m : state.assembly->GetMates())
    CHECK(m.error.empty());
  const glm::mat4 twoBolts = glm::inverse(worldOf(topOcc)) * worldOf(bottomOcc);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++)
      CHECK_THAT(twoBolts[c][r], WithinAbs(before[c][r], 1e-3));
  // A part clamped in the MIDDLE of the stack is joined too. The alternator's
  // stator sits between two housings and is bolted to neither, which is the
  // same report one layer in: mating only the two ENDS of a joint leaves
  // whatever it clamps between them floating.
  MakeMultiBorePlate(state, "Middle", 8.0, 6.6, bores);
  ui::SetActivePart(state, ui::AddAssembly(state, "Sandwich"));
  const uint64_t s1 = place("Top", glm::vec3(0.0f));
  const uint64_t s2 = place("Middle", glm::vec3(0.0f, 0.0f, -8.0f));
  const uint64_t s3 = place("Bottom", glm::vec3(0.0f, 0.0f, -34.0f));
  const ui::FastenerFit sandwich =
      ui::FitFastenerToHole(state, ui::RimPick{s1, topRims[0]}, request);
  INFO(sandwich.why);
  REQUIRE(sandwich.ok);
  CHECK(sandwich.mates.size() == 2);             // one per interface
  CHECK(state.assembly->GetMates().size() == 2); // Top-Middle, Middle-Bottom
  CHECK(ui::SolveActiveAssembly(state) == 0);
  const auto sWorld = [&](uint64_t id) {
    return ui::OccurrenceMatrix(*state.assembly->FindById(id));
  };
  const glm::mat4 midWas = glm::inverse(sWorld(s1)) * sWorld(s2);
  const glm::mat4 lowWas = glm::inverse(sWorld(s1)) * sWorld(s3);
  state.assembly->FindById(s1)->position += glm::vec3(4.0f, 0.0f, 7.0f);
  CHECK(ui::SolveActiveAssembly(state) == 0);
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 4; r++) {
      CHECK_THAT((glm::inverse(sWorld(s1)) * sWorld(s2))[c][r],
                 WithinAbs(midWas[c][r], 1e-3));
      CHECK_THAT((glm::inverse(sWorld(s1)) * sWorld(s3))[c][r],
                 WithinAbs(lowWas[c][r], 1e-3));
    }

  // A part further down the line than any screw of the size reaches is NOT
  // in the joint, however it lines up: the pan/tilt head's block screws point
  // at the camera 200 mm on, and the bolt put its nut on the camera and
  // bolted the cradle to the yoke, so the head could not tilt.
  MakeMultiBorePlate(state, "Far", 10.0, 6.6, {});
  ui::SetActivePart(state, ui::AddAssembly(state, "Far rig"));
  const uint64_t f1 = place("Top", glm::vec3(0.0f));
  const uint64_t f2 = place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));
  const uint64_t f3 = place("Far", glm::vec3(0.0f, 0.0f, -246.0f));
  const ui::FastenerFit far =
      ui::FitFastenerToHole(state, ui::RimPick{f1, topRims[0]}, request);
  INFO(far.why);
  REQUIRE(far.ok);
  CHECK_FALSE(far.blind);
  CHECK(far.grip < 60.0); // Top, Bottom and the nut, nowhere near Far
  CHECK(far.mates.size() == 1);
  for (const Mate& m : state.assembly->GetMates())
    CHECK((m.a.occurrenceId != f3 && m.b.occurrenceId != f3));
  CHECK(state.assembly->FindById(far.placed.back())->attachedTo == f2);
}

TEST_CASE("Placing a fastener is one undo step", "[actions][parts]") {
  // Neither add_fastener nor fit_fastener took an assembly snapshot, so
  // Ctrl+Z skipped the placement and undid whatever came before it
  // (docs/parts/README.md#placing-is-one-undo-step).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const std::vector<ElementRef> topRims =
      MakeMultiBorePlate(state, "Top", 12.0, 6.6, {0.0});
  MakeMultiBorePlate(state, "Bottom", 26.0, 6.6, {0.0});
  REQUIRE(topRims.size() == 1);
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const auto place = [&](const char* part, glm::vec3 at) {
    ui::SnapshotAssembly(state); // the steps an undo must NOT take back
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t topOcc = place("Top", glm::vec3(0.0f));
  place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));
  const size_t steps = state.assemblyHistory.undo.size();

  // A whole joint — screw, nut, mate — is ONE step.
  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, topRims[0]}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.size() == 2);
  CHECK(state.assemblyHistory.undo.size() == steps + 1);
  REQUIRE(ui::UndoAssembly(state));
  CHECK(state.assembly->GetOccurrences().size() == 2);
  CHECK(state.assembly->GetMates().empty());
  REQUIRE(ui::RedoAssembly(state));
  CHECK(state.assembly->GetOccurrences().size() == 4);
  CHECK(state.assembly->GetMates().size() == 1);

  // A lone placement is its own step, and a refused one is none.
  const size_t afterFit = state.assemblyHistory.undo.size();
  std::string error;
  REQUIRE(ui::AddFastener(state, "iso4762", "M6", 20.0, "", {0, 0, 40},
                          {1, 0, 0, 0}, &error) != 0);
  CHECK(state.assemblyHistory.undo.size() == afterFit + 1);
  CHECK(ui::AddFastener(state, "iso4762", "M5.5", 20.0, "", {0, 0, 40},
                        {1, 0, 0, 0}, &error) == 0);
  CHECK(state.assemblyHistory.undo.size() == afterFit + 1);
  REQUIRE(ui::UndoAssembly(state));
  CHECK(state.assembly->GetOccurrences().size() == 4);
}

TEST_CASE("A placed fastener rides on the part it bears on",
          "[actions][parts]") {
  // Reported from use: "I get surprised by the parts and fasteners being
  // movable after having placed them". Two halves to that — a placed screw
  // had a drag gizmo (GizmoOccurrence hands one to any selected non-fixed
  // occurrence) AND did not follow its plate, because the solver leaves an
  // unmated occurrence untouched. Neither held nor carried.
  //
  // Not a mate: the HARDWARE is a zero-DOF leaf, so this is a composition
  // (docs/parts/README.md#attached-and-mated). The joint between the two PARTS
  // is a mate, and it took a second report to see that — see "A bolt through
  // two parts mates them" below.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Bottom", 26.0, 6.6, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t topOcc = place("Top", glm::vec3(0.0f));
  const uint64_t bottomOcc = place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));

  ui::FastenerRequest request;
  request.nut = "iso4032";
  request.washerUnderHead = true;
  request.washerUnderNut = true;
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.size() == 4);

  const auto occOf = [&](uint64_t id) { return state.assembly->FindById(id); };
  // The head end rides the part the rim was picked in; the far end rides
  // whatever the axis leaves LAST. Attaching the nut to the near plate would
  // stretch a rigid group across a joint that is allowed to open.
  CHECK(occOf(fit.placed[0])->attachedTo == topOcc);    // screw
  CHECK(occOf(fit.placed[1])->attachedTo == topOcc);    // washer under head
  CHECK(occOf(fit.placed[2])->attachedTo == bottomOcc); // washer under nut
  CHECK(occOf(fit.placed[3])->attachedTo == bottomOcc); // nut

  // Move the plate: the screw goes with it. This is the half check_fasteners
  // could only report after the fact.
  const glm::vec3 screwWas = occOf(fit.placed[0])->position;
  const glm::vec3 nutWas = occOf(fit.placed[3])->position;
  state.assembly->FindById(topOcc)->position += glm::vec3(0.0f, 5.0f, 0.0f);
  state.assembly->FindById(bottomOcc)->position += glm::vec3(0.0f, 5.0f, 0.0f);
  CHECK(assembly::ApplyAttachments(*state.assembly,
                                   ui::PartResolverFor(state)) == 4);
  CHECK_THAT(occOf(fit.placed[0])->position.y,
             WithinAbs(screwWas.y + 5.0, 1e-4));
  CHECK_THAT(occOf(fit.placed[3])->position.y, WithinAbs(nutWas.y + 5.0, 1e-4));
  // And nothing else moved: an attachment is a composition, so re-running it
  // with nothing changed is a no-op rather than a slow drift.
  CHECK(assembly::ApplyAttachments(*state.assembly,
                                   ui::PartResolverFor(state)) == 0);

  // Deleting the plate takes what rides on it — a screw whose plate is gone
  // is not a screw, and an orphan is the floating hardware this was for.
  ui::SelectOccurrence(state, topOcc);
  CHECK(ui::DeleteSelectedOccurrences(state) == 3); // the plate + 2 riders
  CHECK(occOf(fit.placed[0]) == nullptr);
  CHECK(occOf(fit.placed[1]) == nullptr);
  CHECK(occOf(fit.placed[3]) != nullptr); // the nut rides the OTHER plate
}

// Found on the FS car: a screw in a plate beside AMK's inverter kit, one
// imported body of 71,000 faces, did not answer in five minutes. The hole's
// seat was looked for on EVERY face of the part -- each asked FacePlane,
// each walking the shape to its face -- where only the faces the screw's
// axis passes can hold its seat or its bore
// (docs/parts/README.md#attached-and-mated). A cost check: the faces it
// asks about are counted, not timed.
TEST_CASE("A hole's seat is looked for on the faces its axis passes, not on "
          "every face beside it",
          "[actions][parts]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  // The kit's stand-in: two hundred blocks beside the hole, 1,200 faces.
  Document& doc = *state.document;
  for (int k = 0; k < 200; k++)
    doc.AddFeature(std::make_unique<BoxFeature>(
        "Kit " + std::to_string(k),
        glm::vec3(60.0f + 12.0f * static_cast<float>(k % 20),
                  12.0f * static_cast<float>(k / 20), 0.0f),
        10.0, 10.0, 10.0));
  REQUIRE(doc.Regenerate());
  REQUIRE(doc.GetBodies().size() == 201);
  const uint64_t plate = doc.GetBodies().front().createdBy;
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  Occurrence occ;
  occ.partId = top.partId;
  occ.name = "Top";
  const uint64_t topOcc = state.assembly->AddOccurrence(occ);

  // A head on the plate's top, its axis the bore's.
  const glm::dmat4 head = glm::translate(glm::dmat4(1.0), {0.0, 0.0, 12.0});
  const size_t before = CADShape::FaceFramesComputedOnThisThread();
  std::string why;
  const auto seat = assembly::FindHoleSeat(
      *state.assembly, *state.assembly->FindById(topOcc), head,
      ui::PartResolverFor(state), ui::AssemblyResolverFor(state), &why);
  const size_t asked = CADShape::FaceFramesComputedOnThisThread() - before;
  INFO(why);
  REQUIRE(seat.has_value());
  CHECK(seat->face.featureId == plate);
  // The plate's top, bottom and bore, and nothing of the kit.
  INFO(asked << " face frames computed");
  CHECK(asked <= 6);
}

TEST_CASE("A placed fastener follows its hole when the hole moves in its part",
          "[actions][parts]") {
  // Found on the pan/tilt head: `base_t` 2 mm more moved the yoke's geometry
  // 2 mm up its own Z, and the twelve pieces fit_fastener had placed stayed
  // at the offset they were placed at, 2 mm into the yoke. The plate did
  // not MOVE — its hole did, inside it — so riding the plate's frame was not
  // enough (docs/parts/README.md#attached-and-mated).
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  const DrilledPlate bottom = MakePlate(state, "Bottom", 26.0, 6.6, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t topOcc = place("Top", glm::vec3(0.0f));
  place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));

  ui::FastenerRequest request;
  request.nut = "iso4032";
  request.washerUnderHead = true;
  request.washerUnderNut = true;
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.size() == 4); // screw, washer, washer, nut
  CHECK(fit.warnings.empty());
  const auto occOf = [&](uint64_t id) { return state.assembly->FindById(id); };
  // Every piece is tied to a hole: the head end's to Top's top face and
  // bore, the far end's to Bottom's under face and bore.
  for (const uint64_t id : fit.placed) {
    INFO(occOf(id)->name << " " << occOf(id)->attachWarning);
    CHECK(occOf(id)->attachSeat.IsSet());
  }
  CHECK(occOf(fit.placed[0])->attachSeat.face.featureId ==
        occOf(fit.placed[1])->attachSeat.face.featureId);
  CHECK(occOf(fit.placed[3])->attachSeat.face.name ==
        occOf(fit.placed[2])->attachSeat.face.name);

  // Placing moved nothing, and a solve with nothing changed moves nothing.
  std::vector<glm::dvec3> was;
  for (const uint64_t id : fit.placed)
    was.push_back(occOf(id)->position);
  const assembly::SolveReport still = ui::SolveActiveAssemblyReport(state);
  CHECK(still.erroredAttachments == 0);
  for (size_t i = 0; i < was.size(); i++)
    CHECK(glm::length(occOf(fit.placed[i])->position - was[i]) < 1e-6);
  CHECK(ui::CheckFasteners(state).findings.empty());

  // A file from before v157 rides the PART's frame: the nut written that
  // way is tied to its hole by the first solve, where it already stands.
  {
    Occurrence* nut = occOf(fit.placed[3]);
    const Occurrence* parent = occOf(nut->attachedTo);
    const glm::dquat inv = glm::inverse(parent->orientation);
    nut->attachSeat = {};
    nut->attachOffset = inv * (nut->position - parent->position);
    nut->attachRotation = inv * nut->orientation;
    nut->attachSearched = false;
    CHECK(ui::SolveActiveAssemblyReport(state).erroredAttachments == 0);
    CHECK(nut->attachSeat.IsSet());
    CHECK(nut->attachWarning.empty());
    CHECK(glm::length(nut->position - was[3]) < 1e-6);
  }

  // Top 5 mm thicker (its top face rises) and BOTH bores 3 mm along X. The
  // plates do not move; their holes do.
  const auto reshape = [&](const DrilledPlate& plate, double thickness,
                           double boreX) {
    Document* doc = ui::PartDocById(state, plate.partId);
    REQUIRE(doc != nullptr);
    for (const auto& f : doc->GetFeatures()) {
      if (auto* box = dynamic_cast<BoxFeature*>(f.get()))
        box->depth = thickness;
      if (auto* bore = dynamic_cast<CylinderFeature*>(f.get())) {
        bore->height = thickness + 2.0;
        bore->center.x = boreX;
      }
    }
    doc->Regenerate();
    for (const auto& f : doc->GetFeatures())
      REQUIRE(f->GetError().empty());
  };
  reshape(top, 17.0, 3.0);
  reshape(bottom, 26.0, 3.0);
  const assembly::SolveReport moved = ui::SolveActiveAssemblyReport(state);
  CHECK(moved.erroredAttachments == 0);
  // The head end rose with Top's face; the far end stayed with Bottom's.
  // Both moved with their bores.
  const glm::dvec3 up(3.0, 0.0, 5.0), across(3.0, 0.0, 0.0);
  CHECK(glm::length(occOf(fit.placed[0])->position - (was[0] + up)) < 1e-6);
  CHECK(glm::length(occOf(fit.placed[1])->position - (was[1] + up)) < 1e-6);
  CHECK(glm::length(occOf(fit.placed[2])->position - (was[2] + across)) < 1e-6);
  CHECK(glm::length(occOf(fit.placed[3])->position - (was[3] + across)) < 1e-6);

  // The stack under the screw is now 5 mm longer than it was sized for:
  // 1.6 + 17 + 26 + 1.6 + a 5.2 nut = 51.4 against an M6x50.
  {
    const ui::FastenerReport report = ui::CheckFasteners(state);
    REQUIRE(report.findings.size() == 1);
    INFO(report.findings.front().why);
    CHECK(report.findings.front().occurrence == fit.placed[0]);
    CHECK(report.findings.front().why.find("too short") != std::string::npos);
  }
  // ...and THINNER, 6 mm: 40.4, which an M6x45 spans.
  reshape(top, 6.0, 3.0);
  CHECK(ui::SolveActiveAssemblyReport(state).erroredAttachments == 0);
  CHECK(glm::length(occOf(fit.placed[0])->position -
                    (was[0] + glm::dvec3(3.0, 0.0, -6.0))) < 1e-6);
  {
    const ui::FastenerReport report = ui::CheckFasteners(state);
    REQUIRE(report.findings.size() == 1);
    INFO(report.findings.front().why);
    CHECK(report.findings.front().why.find("longer than its stack needs") !=
          std::string::npos);
    CHECK(report.findings.front().why.find("45 mm") != std::string::npos);
  }

  // The hole is gone (Top's drilling suppressed): the head end cannot stand
  // anywhere true. It stays where it was and says so — in the solve, on the
  // occurrence, and in the fastener check — never quietly.
  const glm::dvec3 headWas = occOf(fit.placed[0])->position;
  {
    Document* doc = ui::PartDocById(state, top.partId);
    for (const auto& f : doc->GetFeatures())
      if (dynamic_cast<BooleanFeature*>(f.get()) != nullptr)
        f->SetSuppressed(true);
    doc->Regenerate();
  }
  const assembly::SolveReport lost = ui::SolveActiveAssemblyReport(state);
  CHECK(lost.erroredAttachments == 2); // the screw and its washer
  INFO(occOf(fit.placed[0])->attachError);
  CHECK(occOf(fit.placed[0])->attachError.find("seat in Top is gone") !=
        std::string::npos);
  CHECK(occOf(fit.placed[1])->attachError.size() > 0);
  CHECK(occOf(fit.placed[3])->attachError.empty()); // Bottom's is still there
  CHECK(glm::length(occOf(fit.placed[0])->position - headWas) < 1e-9);
  const ui::FastenerReport report = ui::CheckFasteners(state);
  size_t notInHole = 0;
  for (const ui::FastenerCheck& c : report.findings)
    if (c.why.find("is not in its hole") != std::string::npos)
      notInHole++;
  CHECK(notInHole == 2);

  // Saved and read back, the hole travels with the rider.
  const nlohmann::json j = DocumentIO::OccurrenceToJson(*occOf(fit.placed[0]));
  REQUIRE(j.contains("attach_seat"));
  const Occurrence back = DocumentIO::OccurrenceFromJson(j);
  CHECK(back.attachSeat.face.name ==
        occOf(fit.placed[0])->attachSeat.face.name);
  CHECK(back.attachSeat.axis.name ==
        occOf(fit.placed[0])->attachSeat.axis.name);
  // Half a hole is refused, not read as "no hole" (which would put the
  // offset in the part's frame and load it somewhere else).
  nlohmann::json half = j;
  half["attach_seat"].erase("axis");
  CHECK_THROWS_WITH(DocumentIO::OccurrenceFromJson(half),
                    Catch::Matchers::ContainsSubstring("attach_seat needs"));
}

TEST_CASE("A seated fastener follows its hole through a later modification, "
          "not through a split",
          "[actions][parts]") {
  // A chamfer on a bolt hole's rim MODIFIES the bore and the face round it
  // (their names gain ";M<chamfer>"), and the screw, its washer and its nut
  // fell out of their seats: a seat named the faces exactly. A modified
  // face is the same face (docs/parts/README.md#attached-and-mated). A face
  // cut in TWO is not: on the pan/tilt head, a yoke whose joint-screw holes
  // broke out through the part's end split each bore into ";M39.0" and
  // ";M39.1", and that must still say so.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  Occurrence plate;
  plate.partId = ui::PartIdByName(state, "Top");
  plate.name = "Top";
  const uint64_t topOcc = state.assembly->AddOccurrence(plate);

  ui::FastenerRequest request;
  request.washerUnderHead = true;
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.size() == 2); // screw, washer
  const auto occOf = [&](uint64_t id) { return state.assembly->FindById(id); };
  const AttachSeat seat = occOf(fit.placed[0])->attachSeat;
  REQUIRE(seat.IsSet());
  std::vector<glm::dvec3> was;
  for (const uint64_t id : fit.placed)
    was.push_back(occOf(id)->position);

  Document* doc = ui::PartDocById(state, top.partId);
  REQUIRE(doc != nullptr);
  const auto faceNamed = [&](const std::string& prefix) {
    std::vector<std::string> out;
    for (const auto& [i, n] : doc->GetBodies().front().elementMap.names)
      if (n.compare(0, prefix.size(), prefix) == 0)
        out.push_back(n);
    return out;
  };

  // The rim chamfered: both seat faces are renamed, the seat is not lost.
  doc->AddFeature(std::make_unique<FilletFeature>(
      "Rim", std::vector{top.topRim}, 0.5, EdgeBlendOp::Chamfer));
  doc->Regenerate();
  for (const auto& f : doc->GetFeatures())
    REQUIRE(f->GetError().empty());
  const std::string chamfer =
      ";M" + std::to_string(doc->GetFeatures().back()->GetId());
  REQUIRE(doc->GetBodies().front().elementMap.Resolve(seat.face.name) ==
          std::nullopt);
  REQUIRE(faceNamed(seat.face.name) ==
          std::vector<std::string>{seat.face.name + chamfer});
  REQUIRE(faceNamed(seat.axis.name) ==
          std::vector<std::string>{seat.axis.name + chamfer});
  {
    const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
    INFO(occOf(fit.placed[0])->attachError);
    CHECK(rep.erroredAttachments == 0);
    for (size_t i = 0; i < was.size(); i++) {
      CHECK(occOf(fit.placed[i])->attachError.empty());
      CHECK(glm::length(occOf(fit.placed[i])->position - was[i]) < 1e-9);
    }
    // Followed, not rewritten: take the chamfer away and the names it
    // stored resolve again as they are.
    CHECK(occOf(fit.placed[0])->attachSeat.face.name == seat.face.name);
    CHECK(occOf(fit.placed[0])->attachSeat.axis.name == seat.axis.name);
  }
  // A mate is not a seat: its connector still names the one face it means
  // and says it was modified.
  {
    Connector c;
    c.occurrenceId = topOcc;
    c.anchor.face = seat.axis;
    std::string why;
    CHECK_FALSE(assembly::ConnectorLocalFrame(c, *state.assembly,
                                              ui::PartResolverFor(state), &why)
                    .has_value());
    CHECK(why.find("modified by a later feature") != std::string::npos);
  }

  // A slot across the hole cuts the bore in two (its top face stays one
  // face, ringing the hole and the slot): no one face to sit in.
  auto slotSketch = std::make_unique<SketchFeature>(
      "Slot", SketchPlane(PlaneType::XY, glm::vec3(0.0f, 0.0f, -1.0f)));
  slotSketch->AddRectangle({-0.5, -10.0}, {0.5, 10.0});
  doc->AddFeature(std::move(slotSketch));
  doc->AddFeature(std::make_unique<ExtrudeFeature>(
      "Slot", doc->GetFeatures().back()->GetId(), 14.0, ExtrudeMode::Cut));
  doc->Regenerate();
  for (const auto& f : doc->GetFeatures())
    REQUIRE(f->GetError().empty());
  const std::string slot = std::to_string(doc->GetFeatures().back()->GetId());
  // Three pieces: the two arcs either side of the slot, one of them across
  // the cylinder's seam.
  const std::vector<std::string> pieces = faceNamed(seat.axis.name);
  for (const std::string& n : pieces)
    UNSCOPED_INFO(n);
  REQUIRE(pieces.size() == 3);
  const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
  CHECK(rep.erroredAttachments == 2);
  const std::string& err = occOf(fit.placed[0])->attachError;
  INFO(err);
  CHECK(err.find("its axis") != std::string::npos);
  CHECK(err.find("feature " + slot + " split the face into 3 pieces") !=
        std::string::npos);
  CHECK(glm::length(occOf(fit.placed[0])->position - was[0]) < 1e-9);
}

TEST_CASE("A bolted joint holds its HOLES together when its parts change "
          "shape",
          "[actions][parts][assembly]") {
  // The pan/tilt head at 1.8 kg: every worm block bolted to the yoke missed
  // its joint by 5 mm, and the mechanism solved at no sample. The joint's
  // mate anchored on the two interface faces, whose centroids it held apart
  // by the dx/dy measured at the fit; the parts grew unevenly, the centroids
  // moved against the holes, and the screws no longer went through both. It
  // snaps each side to its hole's rim now.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Bottom", 26.0, 6.6, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t topOcc = place("Top", glm::vec3(0.0f));
  const uint64_t bottomOcc = place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));
  state.assembly->FindById(bottomOcc)->fixed = true;

  ui::FastenerRequest request;
  request.nut = "iso4032";
  const ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.mates.size() == 1);
  const Mate* mate = state.assembly->FindMateById(fit.mates.front());
  REQUIRE(mate != nullptr);
  CHECK(mate->a.anchor.snapEdge.IsSet());
  CHECK(mate->b.anchor.snapEdge.IsSet());
  // Hole to hole: nothing in the plane between them to hold.
  CHECK_THAT(mate->dx, WithinAbs(0.0, 1e-6));
  CHECK_THAT(mate->dy, WithinAbs(0.0, 1e-6));
  const glm::dvec3 topWas = state.assembly->FindById(topOcc)->position;

  // Top grows 30 mm on +X only: its under face's centroid moves 15 mm, its
  // hole does not. The joint keeps the holes in line, so Top stays put.
  Document* doc = ui::PartDocById(state, top.partId);
  REQUIRE(doc != nullptr);
  for (const auto& f : doc->GetFeatures())
    if (auto* box = dynamic_cast<BoxFeature*>(f.get()))
      box->width = 90.0;
  doc->Regenerate();
  for (const auto& f : doc->GetFeatures())
    REQUIRE(f->GetError().empty());
  const assembly::SolveReport rep = ui::SolveActiveAssemblyReport(state);
  CHECK(rep.erroredMates == 0);
  INFO(state.assembly->FindById(topOcc)->position.x);
  CHECK(glm::length(state.assembly->FindById(topOcc)->position - topWas) <
        1e-6);
}

TEST_CASE("A hole that says what it is for is believed over its diameter",
          "[actions][parts]") {
  // The payoff hole-standards.md was written for, and the refusal F1 promised
  // and could not make. A blind CLEARANCE hole and a blind TAPPED hole look
  // identical to a traversal — same axis, same depth — and a machine screw
  // has nothing to bite in the first. Only the hole can say which it is.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const auto plate = [&](const char* name, const char* fitKind) {
    const size_t tab = ui::AddPart(state, name);
    ui::SetActivePart(state, tab);
    Document& doc = *state.document;
    doc.AddFeature(std::make_unique<BoxFeature>(
        name, glm::vec3(-30.0f, -30.0f, 0.0f), 60.0, 60.0, 20.0));
    // On the plate's top face: the hole drills along -normal, i.e. down.
    auto sketch = std::make_unique<SketchFeature>(
        "Centre", SketchPlane(PlaneType::XY, glm::vec3(0.0f, 0.0f, 20.0f)));
    sketch::Point centre;
    centre.p = glm::vec2(0.0f, 0.0f);
    centre.id = 1;
    sketch->entities.push_back(centre);
    doc.AddFeature(std::move(sketch));
    // AFTER adding: the document assigns the id, so asking before gives 0 and
    // the hole then reports a missing sketch.
    const uint64_t sketchId = doc.GetFeatures().back()->GetId();
    auto hole = std::make_unique<HoleFeature>("Drill", sketchId,
                                              HoleKind::Simple, 1.0, 12.0);
    hole->fitThread = "M6";
    hole->fitKind = fitKind;
    doc.AddFeature(std::move(hole));
    const auto* made =
        dynamic_cast<const HoleFeature*>(doc.GetFeatures().back().get());
    INFO(made->GetError());
    REQUIRE(made->GetError().empty());
    return std::make_pair(tab, made->diameter);
  };

  // The fit DERIVED the bore: 6.6 for a normal clearance, 5.0 tapped.
  const auto [clearTab, clearDia] = plate("Clearance", "normal");
  CHECK_THAT(clearDia, WithinAbs(6.6, 1e-9));
  const auto [tapTab, tapDia] = plate("Tapped", "tapped");
  CHECK_THAT(tapDia, WithinAbs(5.0, 1e-9));

  const auto topRimOf = [&](size_t tab) {
    ui::SetActivePart(state, tab);
    const Body& body = state.document->GetBodies().front();
    ElementRef rim;
    double best = -1e9;
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const std::optional<Measure::EdgeInfo> edge =
          Measure::DescribeEdgeAt(body, index);
      if (!edge || edge->kind != "circle")
        continue;
      if (edge->midpoint.z > best) {
        best = edge->midpoint.z;
        rim = ElementRef{body.createdBy, mapped};
      }
    }
    return rim;
  };
  const ElementRef clearRim = topRimOf(clearTab);
  const ElementRef tapRim = topRimOf(tapTab);
  REQUIRE(clearRim.IsSet());
  REQUIRE(tapRim.IsSet());

  ui::FastenerRequest dry;
  dry.dryRun = true;

  // The TAPPED one takes a screw, and its size is a FACT out of the hole
  // rather than a diameter read backwards — 5.0 is no clearance size at all,
  // so the backwards lookup would have refused it outright.
  ui::SetActivePart(state, ui::AddAssembly(state, "Tapped rig"));
  Occurrence t;
  t.partId = state.parts[tapTab].id;
  t.name = "Tapped";
  const uint64_t tapOcc = state.assembly->AddOccurrence(t);
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{tapOcc, tapRim}, dry);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK(fit.size == "M6");
  CHECK(fit.clearance == "tapped");
  CHECK(fit.blind);

  // The CLEARANCE one is the same shape and holds nothing, and now says so.
  ui::SetActivePart(state, ui::AddAssembly(state, "Clearance rig"));
  Occurrence c;
  c.partId = state.parts[clearTab].id;
  c.name = "Clearance";
  const uint64_t clearOcc = state.assembly->AddOccurrence(c);
  fit = ui::FitFastenerToHole(state, ui::RimPick{clearOcc, clearRim}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("CLEARANCE hole") != std::string::npos);
  CHECK(fit.why.find("nothing to bite") != std::string::npos);
}

TEST_CASE("A rim on two placements of one part names which",
          "[actions][parts]") {
  // The bug the click path would have hit on its first try, found while
  // planning it (docs/parts/README.md#deriving-a-fastener-from-a-hole): every
  // occurrence of a part carries every one of its element names, so an
  // ElementRef alone does not name a rim in an assembly. Resolving it by first
  // match put the fastener at the NEAR end of a joint made of two of the same
  // plate — the ordinary case, and wrong in a way nothing shows.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate bar = MakePlate(state, "Bar", 10.0, 6.6, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Stack"));
  const auto place = [&](float z) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, "Bar");
    occ.name = "Bar";
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t near = place(0.0f);  // spans z 0..10
  const uint64_t far = place(-10.0f); // spans z -10..0

  ui::FastenerRequest dry;
  dry.dryRun = true;

  // With no occurrence named it REFUSES, naming both placements. Taking the
  // first is exactly the substitution this codebase refuses everywhere else,
  // and here the substitute looks perfect in the viewport.
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{0, bar.topRim}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("2 placements") != std::string::npos);
  CHECK(fit.why.find("unique within a PART") != std::string::npos);
  CHECK(fit.why.find("occurrence") != std::string::npos);

  // Named, each resolves to ITS OWN rim. The near plate's rim is at the top
  // of the stack and spans both; the far plate's is 10 mm lower and spans
  // only itself, because the stack below it is empty.
  fit = ui::FitFastenerToHole(state, ui::RimPick{near, bar.topRim}, dry);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.grip, WithinAbs(20.0, 1e-3));

  fit = ui::FitFastenerToHole(state, ui::RimPick{far, bar.topRim}, dry);
  INFO(fit.why);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.grip, WithinAbs(10.0, 1e-3));

  // And an occurrence that does not carry it says so rather than falling
  // back to one that does.
  fit = ui::FitFastenerToHole(state, ui::RimPick{9999, bar.topRim}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("does not carry that rim") != std::string::npos);
}

TEST_CASE("Save works from every kind of tab, not just a part", "[actions]") {
  // Reported 2026-09-01 from a real session: File > Save and File > Save As
  // did nothing and opened no dialog, while File > Open opened one — which
  // read as a broken dialog and was a broken GUARD. Both save paths tested
  // `state.document`, and that is NULL on an assembly or a drawing tab
  // (AddAssembly/AddDrawing null it), so you could build a whole assembly,
  // press Ctrl+S, and get no file and no message.
  //
  // Driven through ui::SaveProjectAction — the same entry the menu item and
  // the Ctrl+S binding both call — with a project path already set, so it
  // takes the save-in-place branch and never reaches a native dialog. That
  // matters here beyond speed: a stray dialog in a test run puts a real file
  // picker on the developer's desktop.
  namespace fs = std::filesystem;

  const auto saveFrom = [](const std::string& what, auto&& openTab) {
    ui::AppState state;
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.document->AddFeature(std::make_unique<BoxFeature>(
        "Block", glm::vec3(0.0f), 10.0, 10.0, 10.0));

    const fs::path dir =
        fs::temp_directory_path() / ("designer_save_" + what + "_tab");
    fs::remove_all(dir);
    // Stamped against a path that does not exist yet, so the F8 "changed on
    // disk" guard has nothing to complain about and the write goes through.
    ui::MarkProjectSaved(state, dir.string(), "save");

    openTab(state);
    ui::SaveProjectAction(state);

    INFO("saving from a " << what << " tab wrote nothing to " << dir);
    const bool wrote = fs::exists(dir);
    fs::remove_all(dir);
    return wrote;
  };

  CHECK(saveFrom("part", [](ui::AppState&) {}));
  CHECK(saveFrom("assembly", [](ui::AppState& state) {
    ui::SetActivePart(state, ui::AddAssembly(state, "Assembly"));
    REQUIRE(state.document == nullptr); // the condition that broke it
  }));
  CHECK(saveFrom("drawing", [](ui::AppState& state) {
    ui::SetActivePart(state, ui::AddDrawing(state, "Drawing"));
    REQUIRE(state.document == nullptr);
  }));
}

TEST_CASE(
    "A joint is derived whole: washers, nut and a length that covers them",
    "[actions][parts]") {
  // docs/parts/README.md#deriving-a-fastener-from-a-hole. The argument for
  // deriving at all is that a typed length is right for the stack somebody had
  // in mind and wrong for every other — and a joint is where that bites
  // hardest, because a screw sized for the plates and THEN fitted with two
  // washers and a nut is too short by the 8.4 mm of hardware and looks
  // perfectly correct in a viewport.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Bottom", 26.0, 6.6, -1.0, 0.0);
  const DrilledPlate blind = MakePlate(state, "Blind", 20.0, 6.6, 8.0, 0.0);
  const DrilledPlate tall = MakePlate(state, "Tall", 110.0, 6.6, -1.0, 0.0);

  // Returns the occurrence id: an element name is unique within a PART, so
  // two plates built the same way carry the same one and the id is what tells
  // them apart (docs/parts/README.md#deriving-a-fastener-from-a-hole).
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };

  ui::SetActivePart(state, ui::AddAssembly(state, "Bolted"));
  const uint64_t topOcc = place("Top", glm::vec3(0.0f, 0.0f, 0.0f));
  place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));

  ui::FastenerRequest request;
  request.nut = "iso4032";
  request.washerUnderHead = true;
  request.washerUnderNut = true;
  request.dryRun = true;
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  // 38 mm of plate, two 1.6 mm washers, and the nut's own 5.2 mm — "enough
  // thread to fill the nut" is its height, which is the shortest length at
  // which every one of its threads is engaged.
  CHECK_THAT(fit.grip, WithinAbs(1.6 + 38.0 + 1.6 + 5.2, 1e-3));
  CHECK_THAT(fit.length, WithinAbs(50.0, 1e-9));
  // Without them the same hole wants 40, so the hardware moves the answer two
  // nominal lengths — not a rounding, and not something a person adds in their
  // head reliably.
  ui::FastenerRequest bare;
  bare.dryRun = true;
  CHECK_THAT(ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, bare)
                 .length,
             WithinAbs(40.0, 1e-9));
  CHECK(fit.summary.find("washer 1.6") != std::string::npos);
  CHECK(fit.summary.find("nut 5.2") != std::string::npos);

  // And placed: four occurrences off one pick, three part documents, because
  // the two washers are the same spec and `bom` aggregates them.
  request.dryRun = false;
  fit = ui::FitFastenerToHole(state, ui::RimPick{topOcc, top.topRim}, request);
  INFO(fit.why);
  REQUIRE(fit.ok);
  REQUIRE(fit.placed.size() == 4);
  CHECK(fit.parts[0] == "ISO 4762 M6x50");
  CHECK(fit.parts[1] == "ISO 7089 M6");
  CHECK(fit.parts[2] == "ISO 7089 M6");
  CHECK(fit.parts[3] == "ISO 4032 M6");

  // Each one bearing-face down on the surface it clamps. The screw's own
  // origin is pushed OUT by the washer under its head — placing it at the rim
  // would bury the head in the washer, which renders as a screw sitting a
  // millimetre and a half too low and nothing else.
  const auto at = [&](uint64_t id) {
    for (const Occurrence& o : state.assembly->GetOccurrences())
      if (o.id == id)
        return o.position;
    return glm::dvec3(0.0);
  };
  CHECK_THAT(at(fit.placed[0]).z, WithinAbs(12.0 + 1.6, 1e-3));  // screw
  CHECK_THAT(at(fit.placed[1]).z, WithinAbs(12.0, 1e-3));        // its washer
  CHECK_THAT(at(fit.placed[2]).z, WithinAbs(-26.0, 1e-3));       // far washer
  CHECK_THAT(at(fit.placed[3]).z, WithinAbs(-26.0 - 1.6, 1e-3)); // the nut

  // Nothing is wrong with the joint that was just derived, and the check
  // proves it by RE-deriving rather than by trusting what placed it: the
  // washers and the nut are occurrences on the same axis, so re-traversing
  // finds exactly the 46.4 mm the length was snapped for.
  CHECK(ui::CheckFasteners(state).findings.empty());

  // Then the stack changes under it: the bottom plate is moved 15 mm in a
  // redesign and the joint is left behind. Deriving a length from other
  // documents' geometry cannot be a live binding (A2), so what this has to do
  // is SAY so rather than quietly keep the number it was fitted with.
  //
  // What it says changed with the alternator round, and the change is the
  // point rather than a weakening. A joint now ends at its NUT — the check
  // was calling three correctly sized through-bolts short because the axis
  // ran on into a rib they never spanned — and under that rule this screw
  // does reach its own nut, so "too short" is no longer the true complaint.
  // The true one is that the plate slid over the hardware: the nut is now
  // 15 mm INSIDE the bottom plate, bearing on nothing.
  for (Occurrence& o : state.assembly->GetOccurrences())
    if (o.name == "Bottom")
      o.position.z -= 15.0f;
  state.assembly->BumpVersion(); // the solved poses are cached per version
  const std::vector<ui::FastenerCheck> stale =
      ui::CheckFasteners(state).findings;
  REQUIRE(stale.size() == 1);
  INFO(stale[0].why);
  CHECK(stale[0].part == "ISO 4762 M6x50");
  CHECK(stale[0].why.find("nut buried in Bottom") != std::string::npos);
  CHECK(stale[0].why.find("clamps nothing") != std::string::npos);

  // A nut on a blind hole has nothing to thread onto. Refused by name: the
  // alternative is a nut floating inside the plate, which is invisible from
  // outside and exactly the class of error this whole verb exists to stop.
  ui::SetActivePart(state, ui::AddAssembly(state, "Tall blind joint"));
  const uint64_t tallOcc = place("Tall", glm::vec3(0, 0, 20));
  place("Blind", glm::vec3(0));
  fit = ui::FitFastenerToHole(state, ui::RimPick{tallOcc, tall.topRim}, bare);
  REQUIRE_FALSE(fit.ok);
  CHECK(fit.why.find("thread engagement") != std::string::npos);

  ui::SetActivePart(state, ui::AddAssembly(state, "Tapped"));
  const uint64_t blindOcc = place("Blind", glm::vec3(0.0f));
  ui::FastenerRequest tapped;
  tapped.nut = "iso4032";
  tapped.dryRun = true;
  fit =
      ui::FitFastenerToHole(state, ui::RimPick{blindOcc, blind.topRim}, tapped);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("no far side") != std::string::npos);

  // The other way a fastener goes wrong, which its length alone cannot show:
  // a screw longer than the blind hole it sits in lands on the floor and
  // clamps nothing, while looking identical from outside.
  ui::AddFastener(state, "iso4762", "M6", 20.0, "",
                  glm::vec3(0.0f, 0.0f, 20.0f),
                  glm::quat(0.0f, 1.0f, 0.0f, 0.0f), nullptr);
  const std::vector<ui::FastenerCheck> bottomed =
      ui::CheckFasteners(state).findings;
  REQUIRE(bottomed.size() == 1);
  INFO(bottomed[0].why);
  CHECK(bottomed[0].why.find("bottoms out") != std::string::npos);
  CHECK(bottomed[0].why.find("8 mm") != std::string::npos);

  // And a washer standard that is not a washer, which is the same mistake one
  // level up: it would place a nut under the head and look almost right.
  ui::FastenerRequest wrong;
  wrong.washerUnderHead = true;
  wrong.washer = "iso4032";
  wrong.dryRun = true;
  fit =
      ui::FitFastenerToHole(state, ui::RimPick{blindOcc, blind.topRim}, wrong);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("not a washer") != std::string::npos);
}

TEST_CASE(
    "A fastener derives its size and length from the hole it is picked in",
    "[actions][parts]") {
  // docs/parts/README.md#deriving-a-fastener-from-a-hole, and the four cases
  // that decide whether "derive from the hole" is a real interface or a demo.
  // Each is a finding rather than an obstacle: what the geometry cannot
  // disambiguate gets reported, and what it can rules a fastener out gets
  // refused by name.
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  ui::FastenerRequest dry;
  dry.dryRun = true;

  const DrilledPlate top = MakePlate(state, "Top", 12.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Bottom", 26.0, 6.6, -1.0, 0.0);
  const DrilledPlate blind = MakePlate(state, "Blind", 20.0, 6.6, 8.0, 0.0);
  const DrilledPlate off = MakePlate(state, "Off", 10.0, 6.6, -1.0, 0.0);
  MakePlate(state, "Skew", 10.0, 6.6, -1.0, 20.0);

  // Returns the occurrence id: an element name is unique within a PART, so
  // two plates built the same way carry the same one and the id is what tells
  // them apart (docs/parts/README.md#deriving-a-fastener-from-a-hole).
  const auto place = [&](const char* part, glm::vec3 at) {
    Occurrence occ;
    occ.partId = ui::PartIdByName(state, part);
    occ.name = part;
    occ.position = at;
    return state.assembly->AddOccurrence(occ);
  };

  // 1. Two plates with a 3 mm gap. The gap is SPANNED and named: it is either
  //    an unmodelled gasket or two parts that were meant to touch, and the
  //    geometry cannot tell those apart — so the summary says so and the
  //    length covers it.
  ui::SetActivePart(state, ui::AddAssembly(state, "Gap"));
  uint64_t occ = place("Top", glm::vec3(0.0f, 0.0f, 3.0f));
  place("Bottom", glm::vec3(0.0f, 0.0f, -26.0f));
  ui::FastenerFit fit =
      ui::FitFastenerToHole(state, ui::RimPick{occ, top.topRim}, dry);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.size == "M6"); // read back out of the clearance table
  CHECK(fit.clearance == "Normal");
  CHECK_THAT(fit.grip, WithinAbs(41.0, 1e-3)); // 12 + 3 + 26
  CHECK_FALSE(fit.blind);
  CHECK(fit.summary.find("gap 3") != std::string::npos);
  // 41 is not a length screws are made in; 45 is the next one that is.
  CHECK_THAT(fit.length, WithinAbs(45.0, 1e-9));

  // 2. A blind hole 8 mm into a 20 mm plate. The length is bounded from ABOVE
  //    — a screw that bottoms out clamps nothing — so it snaps DOWN, and the
  //    off-axis probe's 20 mm of plate is not the answer.
  ui::SetActivePart(state, ui::AddAssembly(state, "Blind"));
  occ = place("Blind", glm::vec3(0.0f));
  fit = ui::FitFastenerToHole(state, ui::RimPick{occ, blind.topRim}, dry);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.blind);
  CHECK_THAT(fit.grip, WithinAbs(8.0, 1e-3));
  CHECK_THAT(fit.length, WithinAbs(8.0, 1e-9));

  // 3. The second plate's hole is 20 mm off the axis. Refused, and named as a
  //    misalignment rather than as a shallow hole: told "the hole is 0 mm
  //    deep" a person goes looking for a drilling depth.
  ui::SetActivePart(state, ui::AddAssembly(state, "Skewed"));
  occ = place("Off", glm::vec3(0.0f));
  place("Skew", glm::vec3(0.0f, 0.0f, -10.0f));
  fit = ui::FitFastenerToHole(state, ui::RimPick{occ, off.topRim}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("not lined up") != std::string::npos);
  CHECK(fit.why.find("Skew") != std::string::npos);

  // 4. A rim that is not a rim. A cylindrical FACE has an axis and no
  //    direction, which is why the pick is an edge — and asking with one is
  //    refused rather than guessed at.
  ui::SetActivePart(state, ui::AddAssembly(state, "Bad"));
  occ = place("Top", glm::vec3(0.0f));
  fit = ui::FitFastenerToHole(
      state, ui::RimPick{occ, ElementRef{top.topRim.featureId, "nope"}}, dry);
  CHECK_FALSE(fit.ok);
  INFO(fit.why);
  CHECK(fit.why.find("RIM") != std::string::npos);
}

// ---------------------------------------------------------------------------
// Long operations off the frame (docs/ui/long-operations.md#the-registry)
//
// The registry is polled by the loop and nowhere else; here the loop is the
// test, calling PollBackgroundJobs the way the --headless loop does. Headless,
// because whether a job finishes has nothing to do with a widget.
// ---------------------------------------------------------------------------

namespace {
// The budget is a hang guard, not a speed check. The sanitizers run these
// workers several times slower, and with four suites in parallel an adaptive
// pocket's passes ran past 20 s and failed an assertion that had nothing to
// do with them — under TSan first, then under ASan.
#if defined(__SANITIZE_THREAD__) || defined(__SANITIZE_ADDRESS__)
constexpr int kPumpSlowdown = 5;
#else
constexpr int kPumpSlowdown = 1;
#endif
void PumpUntil(ui::AppState& state, const std::function<bool()>& done,
               int budgetMs = 20000) {
  budgetMs *= kPumpSlowdown;
  const auto t0 = std::chrono::steady_clock::now();
  while (!done()) {
    ui::PollBackgroundJobs(state);
    if (std::chrono::steady_clock::now() - t0 >
        std::chrono::milliseconds(budgetMs))
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
} // namespace

TEST_CASE("a background job is reaped by the loop, listed, and cancelled",
          "[actions][jobs]") {
  ui::AppState state = MakeHeadlessState();
  REQUIRE(ui::ListBackgroundJobs(state).empty());

  std::atomic<int> ticks{0};
  int finished = 0;
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = "test";
  job->label = "Counting to fifty";
  job->cancellable = true;
  ui::BackgroundJob* raw = job.get();
  job->thread = std::thread([raw, &ticks] {
    while (!raw->cancel.load() && ticks.load() < 50) {
      ticks++;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    raw->done.store(true);
  });
  job->finish = [&finished](ui::AppState&) {
    finished++;
    return true;
  };
  ui::StartBackgroundJob(state, std::move(job));

  CHECK(ui::BackgroundJobRunning(state, "test"));
  CHECK_FALSE(ui::BackgroundJobRunning(state, "cam"));
  const std::vector<ui::BackgroundJobInfo> listed =
      ui::ListBackgroundJobs(state);
  REQUIRE(listed.size() == 1);
  CHECK(listed[0].kind == "test");
  CHECK(listed[0].label == "Counting to fifty");
  CHECK(listed[0].cancellable);
  CHECK(listed[0].fraction < 0.0); // indeterminate, honestly

  // Cancel is a request the worker honours between ticks.
  CHECK(ui::CancelBackgroundJobs(state, "test") == 1);
  CHECK(ui::CancelBackgroundJobs(state, "nothing") == 0);
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "test"); });
  CHECK_FALSE(ui::BackgroundJobRunning(state, "test"));
  CHECK(finished == 1);
  CHECK(ticks.load() < 50);
  CHECK(state.backgroundJobs.empty());

  // A finish that asks to be called again is, once per poll, until it says
  // it is done — the sliced-tail shape.
  int calls = 0;
  auto sliced = std::make_unique<ui::BackgroundJob>();
  sliced->kind = "sliced";
  sliced->done.store(true); // no thread at all: finish is the whole job
  sliced->finish = [&calls](ui::AppState&) { return ++calls >= 3; };
  ui::StartBackgroundJob(state, std::move(sliced));
  ui::PollBackgroundJobs(state);
  CHECK(calls == 1);
  CHECK(ui::BackgroundJobRunning(state, "sliced"));
  ui::PollBackgroundJobs(state);
  ui::PollBackgroundJobs(state);
  CHECK(calls == 3);
  CHECK_FALSE(ui::BackgroundJobRunning(state, "sliced"));

  // Join blocks for a running job and applies its finish.
  int late = 0;
  auto slow = std::make_unique<ui::BackgroundJob>();
  slow->kind = "slow";
  ui::BackgroundJob* slowRaw = slow.get();
  slow->thread = std::thread([slowRaw] {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    slowRaw->done.store(true);
  });
  slow->finish = [&late](ui::AppState&) {
    late++;
    return true;
  };
  ui::StartBackgroundJob(state, std::move(slow));
  ui::JoinBackgroundJobs(state, "slow");
  CHECK(late == 1);
  CHECK(state.backgroundJobs.empty());
}

TEST_CASE("a job whose finish polls the registry is not finished inside itself",
          "[actions][jobs]") {
  // check_model's shape: its finish starts a study, and run_study reaps
  // first. The job came back into its own finish, ended there and was freed
  // under the call that was still running it.
  ui::AppState state = MakeHeadlessState();
  int calls = 0, inside = 0, other = 0;
  bool running = false;
  auto outer = std::make_unique<ui::BackgroundJob>();
  outer->kind = "outer";
  outer->done.store(true);
  outer->finish = [&](ui::AppState& s) {
    calls++;
    inside += running ? 1 : 0;
    running = true;
    ui::ReapBackgroundJobs(s);
    running = false;
    return calls >= 2;
  };
  ui::StartBackgroundJob(state, std::move(outer));
  auto next = std::make_unique<ui::BackgroundJob>();
  next->kind = "other";
  next->done.store(true);
  next->finish = [&other](ui::AppState&) { return ++other > 0; };
  ui::StartBackgroundJob(state, std::move(next));

  ui::ReapBackgroundJobs(state);
  CHECK(calls == 1);
  CHECK(other == 1); // the others are reaped from inside
  CHECK(ui::BackgroundJobRunning(state, "outer"));
  ui::ReapBackgroundJobs(state);
  CHECK(calls == 2);
  CHECK(inside == 0);
  CHECK(state.backgroundJobs.empty());
}

TEST_CASE("a fetch runs on the registry and reports through the loop",
          "[actions][jobs]") {
  // A3 phase 2: the sync job (fetch/push/clone) has no poll of its own any
  // more — it is a "sync" entry the loop reaps like any other. A repository
  // with no remote makes the fetch fail fast, which is enough to see the
  // whole path: started, listed, reaped, and its verdict applied.
  ui::AppState state = MakeHeadlessState();
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() /
      ("designer-sync-" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  REQUIRE(GitVault::Init(dir.string()));
  state.projectPath = dir.string();

  REQUIRE(ui::StartFetch(state, "origin", false));
  CHECK(ui::SyncRunning(state));
  CHECK(ui::BackgroundJobRunning(state, "sync"));
  CHECK_FALSE(ui::StartFetch(state, "origin", false)); // one at a time
  {
    const std::vector<ui::BackgroundJobInfo> jobs =
        ui::ListBackgroundJobs(state);
    REQUIRE(jobs.size() == 1);
    CHECK(jobs[0].kind == "sync");
    CHECK(jobs[0].label == "Fetching origin");
  }
  PumpUntil(state, [&] { return !ui::SyncRunning(state); });
  CHECK_FALSE(ui::SyncRunning(state));
  CHECK(state.syncFailed); // there is no origin
  CHECK_FALSE(state.syncMessage.empty());
  std::filesystem::remove_all(dir);
}

// The cancel rule (docs/ui/long-operations.md#the-cancel-rule): git cannot be
// interrupted, so a cancelled clone finishes its transfer -- what it fetched
// is kept -- but the step after it that would replace the open project does
// not run.
TEST_CASE("a cancelled clone keeps what it cloned and does not open it",
          "[actions][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() /
      ("designer-sync-cancel-" + std::to_string(::getpid()));
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  const std::filesystem::path bare = root / "remote.git";
  REQUIRE(std::system(("git init -q --bare '" + bare.string() + "'").c_str()) ==
          0);
  state.projectPath = (root / "open-one").string();
  const std::string before = state.projectPath;
  const std::filesystem::path into = root / "clone";
  REQUIRE(ui::StartClone(state, bare.string(), into.string()));
  REQUIRE(ui::CancelBackgroundJobs(state, "sync") == 1);
  PumpUntil(state, [&] { return !ui::SyncRunning(state); });
  CHECK(state.projectPath == before); // nothing opened in its place
  CHECK_FALSE(state.syncFailed);
  CHECK(state.syncMessage.find("not opened (cancelled)") != std::string::npos);
  CHECK(std::filesystem::exists(into / ".git")); // the clone itself is kept
  std::filesystem::remove_all(root);
}

// Netgen-gated: the job machinery under test is the same either way, but the
// assertions read the RESULTS of a solve, and a build without a mesher stores
// none (fem::Mesh returns "built without FEM support"). The stock-Ubuntu CI
// job is exactly that build.
#ifdef HAVE_NETGEN

TEST_CASE("a study solved on the registry lands in its own simulation, not "
          "the active tab",
          "[actions][jobs][fem]") {
  MEMORY_CEILING(0.14, 5200, 850);
  // A3 phase 3. The FEM polls used to take "the active document", so a solve
  // started on one tab and left for another was not reaped until you came
  // back — and would have been stored into the WRONG document had the poll
  // not been guarded. The job remembers its simulation's slot.
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  auto bar =
      std::make_unique<BoxFeature>("Bar", glm::vec3(0, 0, 0), 100, 10, 10);
  bar->SetMaterial("steel");
  doc.AddFeature(std::move(bar));
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);
  const uint64_t cb = doc.GetBodies()[0].createdBy;
  auto face = [&](int i) {
    return ElementRef{cb, std::to_string(cb) + "/face" + std::to_string(i)};
  };
  fem::Study s = NewStudy(doc, "Bar");
  s.meshSize = 6.0;
  // One solve: this is about where the job lands, and under `auto` the
  // refinement steps outlast the poll on a loaded machine.
  s.converge = fem::ConvergeMode::Never;
  fem::Load fx;
  fx.id = doc.AllocateId();
  fx.type = fem::LoadType::Fixed;
  fx.face = face(0);
  s.loads.push_back(fx);
  fem::Load fo;
  fo.id = doc.AllocateId();
  fo.type = fem::LoadType::Force;
  fo.face = face(1);
  fo.magnitude = 2000.0;
  fo.direction = glm::dvec3(1, 0, 0);
  s.loads.push_back(fo);
  // In the bar's simulation, behind the bar's tab.
  const uint64_t barSlot = state.parts[state.activePart].id;
  const uint64_t simSlot = ui::SimulationSlotFor(state, barSlot, true);
  fem::SimDocument* sim = ui::SimBySlotId(state, simSlot);
  REQUIRE(sim != nullptr);
  sim->RestoreStudy(s);
  const uint64_t studyId = s.id;

  std::string err;
  REQUIRE(ui::StartSimStudyRun(state, simSlot, studyId, &err));
  CHECK(ui::GetStudyRunStatus(state, studyId, simSlot).running);
  CHECK(ui::BackgroundJobRunning(state, "study"));
  CHECK_FALSE(
      ui::StartSimStudyRun(state, simSlot, studyId, &err)); // one at a time
  {
    const std::vector<ui::BackgroundJobInfo> jobs =
        ui::ListBackgroundJobs(state);
    REQUIRE(jobs.size() == 1);
    CHECK(jobs[0].kind == "study");
    CHECK(jobs[0].label == "Solving 'Bar'");
  }

  // Leave for another part while it solves.
  ui::AddPart(state, "Other");
  REQUIRE(state.parts[state.activePart].id != barSlot);
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "study"); });
  ActOnOffThreadMemoryRefusals(); // the job's worker refused it on memory
  CHECK_FALSE(ui::GetStudyRunStatus(state, studyId, simSlot).running);
  CHECK(state.studyJob == nullptr);

  // The bar's simulation has its results.
  sim = ui::SimBySlotId(state, simSlot);
  REQUIRE(sim != nullptr);
  const fem::StudyRuntime* rt = sim->StudyResults(studyId);
  REQUIRE(rt != nullptr);
  CHECK(rt->bodies.size() == 1);
  CHECK(rt->bodies[0].results.maxVonMises > 0.0);
  CHECK(sim->FindStudy(studyId)->error.empty());
  Document* barDoc = ui::PartDocById(state, barSlot);
  REQUIRE(barDoc != nullptr);

  // mesh_study's async path: the plan on this thread, the mesh on a worker,
  // the report where study_status reads it.
  REQUIRE(ui::StartSimMeshRun(state, simSlot, studyId, &err));
  CHECK(ui::GetMeshRunStatus(state, studyId, simSlot).running);
  CHECK(ui::SimMeshReportFor(state, simSlot, studyId) == nullptr);
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "mesh"); });
  ActOnOffThreadMemoryRefusals(); // the job's worker refused it on memory
  const ui::MeshReport* report = ui::SimMeshReportFor(state, simSlot, studyId);
  REQUIRE(report != nullptr);
  CHECK(report->error.empty());
  REQUIRE(report->bodies.size() == 1);
  CHECK(report->bodies[0].name == "Bar");
  CHECK(report->bodies[0].nodes > 0);
  CHECK(report->bodies[0].elements > 0);

  // Cancelled (docs/ui/long-operations.md#the-cancel-rule): the report is a
  // question about the mesh, dropped with it; the part and its solved
  // results are untouched.
  const uint64_t version = barDoc->Version();
  REQUIRE(ui::StartSimMeshRun(state, simSlot, studyId, &err));
  REQUIRE(ui::CancelBackgroundJobs(state, "mesh") == 1);
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "mesh"); });
  ActOnOffThreadMemoryRefusals(); // the job's worker refused it on memory
  CHECK(ui::SimMeshReportFor(state, simSlot, studyId) == nullptr);
  CHECK(barDoc->Version() == version);
  CHECK(ui::SimBySlotId(state, simSlot)->StudyResults(studyId) != nullptr);
}

#endif // HAVE_NETGEN

TEST_CASE("a STEP import runs on the registry and materializes a slice a "
          "poll",
          "[actions][jobs][import]") {
  // A3 phase 4: the worker reads the file, and the main-thread half — one
  // part tab per product, then the assembly — is the job's own `finish`,
  // returning false until the last part so a modal can keep painting.
  ui::AppState state = MakeHeadlessState();
  CADKernel& k = CADKernel::Instance();
  CADKernel::ImportedModel model;
  for (int i = 0; i < 3; i++) {
    model.products.push_back({k.CreateBox(2.0, 2.0, 2.0),
                              "Widget " + std::to_string(i), false,
                              glm::vec3(0.0f)});
    model.instances.push_back(
        {static_cast<size_t>(i),
         glm::translate(glm::mat4(1.0f),
                        glm::vec3(10.0f * static_cast<float>(i), 0, 0)),
         "I" + std::to_string(i)});
  }
  model.instances.push_back(
      {0, glm::translate(glm::mat4(1.0f), glm::vec3(0, 10, 0)), "W0 again"});
  const std::filesystem::path stepPath =
      std::filesystem::temp_directory_path() /
      ("designer-import-" + std::to_string(::getpid()) + ".step");
  REQUIRE(k.SaveSTEPStructured(stepPath.string(), model, "Rig"));

  const size_t tabsBefore = state.parts.size();
  std::string error;
  REQUIRE(ui::StartImport(state, stepPath.string(), &error));
  CHECK(ui::ImportRunning(state));
  CHECK(ui::BackgroundJobRunning(state, "import"));
  CHECK_FALSE(ui::StartImport(state, stepPath.string(), &error));
  {
    const std::vector<ui::BackgroundJobInfo> jobs =
        ui::ListBackgroundJobs(state);
    REQUIRE(jobs.size() == 1);
    CHECK(jobs[0].kind == "import");
    CHECK(jobs[0].cancellable);
  }
  CHECK_FALSE(ui::ImportStatusLine(state).empty());
  PumpUntil(state, [&] { return !ui::ImportRunning(state); });
  CHECK_FALSE(ui::ImportRunning(state));
  CHECK(state.importJob == nullptr);
  INFO(state.importError);
  CHECK(state.importError.empty());
  // Three part tabs and the assembly.
  CHECK(state.parts.size() == tabsBefore + 4);
  REQUIRE(state.assembly != nullptr);
  CHECK(state.assembly->GetOccurrences().size() == 4);
  std::filesystem::remove(stepPath);
}

#ifdef HAVE_CAM
namespace {
ElementRef UpFaceAtZ(const std::vector<Body>& bodies, double z) {
  for (const Body& b : bodies)
    for (const auto& [index, name] : b.elementMap.names) {
      glm::dvec3 o(0.0), n(0.0), u(0.0);
      if (b.shape.FacePlane(index, o, n, u) && n.z > 0.99f &&
          std::abs(o.z - static_cast<float>(z)) < 1e-4f)
        return ElementRef{b.createdBy, name};
    }
  return {};
}

bool SameMoves(const cam::Toolpath& a, const cam::Toolpath& b) {
  if (a.moves.size() != b.moves.size())
    return false;
  for (size_t i = 0; i < a.moves.size(); i++)
    if (a.moves[i].kind != b.moves[i].kind ||
        glm::length(a.moves[i].to - b.moves[i].to) > 1e-9)
      return false;
  return true;
}

bool AnyPending(const ui::AppState& state) {
  return ui::CamToolpathsPending(state);
}
} // namespace

TEST_CASE("an adaptive pocket is cleared off the frame and lands complete",
          "[actions][cam][jobs]") {
  if (!cam::AdaptiveAvailable())
    return;
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  const uint64_t block = AddBox(doc, glm::vec3(0, 0, 0), 40, 30, 20);
  const uint64_t voidId = AddBox(doc, glm::vec3(10, 8, 12), 20, 14, 20);
  doc.AddFeature(std::make_unique<BooleanFeature>("Pocket", block, voidId,
                                                  BooleanOp::Subtract));
  doc.Regenerate();
  const uint64_t partId = state.parts[state.activePart].id;
  ui::CreateJobForPart(state, partId);
  REQUIRE(state.job != nullptr);

  cam::Setup& setup = state.job->AddSetup("Job");
  cam::Tool tool;
  tool.number = 1;
  tool.diameter = 6.0;
  tool.feedCut = 600.0;
  tool.feedPlunge = 200.0;
  setup.tools.push_back(tool);
  setup.safeZ = cam::DeriveSafeZ(setup, ui::JobBodies(state));
  const ElementRef floor = UpFaceAtZ(ui::JobBodies(state), 12.0);
  REQUIRE(floor.IsSet());
  cam::Operation op =
      cam::DeriveOperation(setup, ui::JobBodies(state), cam::OpType::Pocket,
                           ui::TargetFor(state, floor))
          .op;
  op.id = state.job->AllocateId();
  op.name = "Pocket";
  op.type = cam::OpType::Adaptive;
  setup.operations.push_back(op);
  state.camActiveSetup = setup.id;
  const size_t passes = cam::DepthPasses(op).size();
  REQUIRE(passes >= 2);

  // The reference: synchronous, no cache.
  const std::vector<cam::Toolpath> ref =
      cam::GenerateAll(setup, ui::JobBodies(state));
  REQUIRE(ref.size() == 1);
  INFO(ref[0].error);
  REQUIRE(ref[0].error.empty());

  // The panel's path defers: pending at once, a "cam" job running.
  REQUIRE(state.camDeferPasses);
  ui::RefreshCamToolpaths(state);
  REQUIRE(state.camToolpaths.size() == 1);
  CHECK(state.camToolpaths[0].pending);
  CHECK(state.camToolpaths[0].moves.empty()); // nothing previous to keep
  CHECK(ui::BackgroundJobRunning(state, "cam"));
  CHECK(state.camPassBatchTotal == passes);
  CHECK_FALSE(ui::CamToolpathsPendingWhy(state).empty());
  {
    const std::vector<ui::BackgroundJobInfo> jobs =
        ui::ListBackgroundJobs(state);
    REQUIRE(jobs.size() == 1);
    CHECK(jobs[0].kind == "cam");
    CHECK(jobs[0].label.find("Pocket") != std::string::npos);
    CHECK(jobs[0].label.find("1 of " + std::to_string(passes)) !=
          std::string::npos);
    CHECK_FALSE(jobs[0].cancellable);
  }
  // Verification waits for the passes instead of judging the previous file.
  ui::RunCamVerification(state);
  CHECK(state.camVerifyWhenSettled);
  REQUIRE(state.camVerdict.size() == 1);
  CHECK(state.camVerdict[0].text.find("Not verified yet") == 0);

  // Refreshing again while it runs queues nothing twice.
  ui::RefreshCamToolpaths(state);
  CHECK(state.camPassBatchTotal == passes);

  // The loop reaps each pass; the last one regenerates and verifies.
  PumpUntil(state, [&] { return !AnyPending(state); });
  CHECK_FALSE(AnyPending(state));
  CHECK_FALSE(ui::BackgroundJobRunning(state, "cam"));
  REQUIRE(state.camToolpaths.size() == 1);
  CHECK(state.camToolpaths[0].error.empty());
  CHECK(SameMoves(state.camToolpaths[0], ref[0]));
  CHECK(state.camAdaptiveCache.Size() == passes);
  CHECK_FALSE(state.camVerifyWhenSettled);
  CHECK_FALSE(state.camVerdict.empty());
  CHECK(state.camVerdict[0].text.find("Not verified") == std::string::npos);
  CHECK(state.camPassBatchTotal == 0); // the batch is over

  // An unrelated regenerate (an undo would do this) is a cache hit: no job.
  const size_t hits = state.camAdaptiveCache.hits;
  ui::RefreshCamToolpaths(state);
  CHECK_FALSE(AnyPending(state));
  CHECK_FALSE(ui::BackgroundJobRunning(state, "cam"));
  CHECK(state.camAdaptiveCache.hits > hits);

  // A pending toolpath keeps the previous moves for the backplot.
  state.camAdaptiveCache.Clear();
  ui::RefreshCamToolpaths(state);
  REQUIRE(AnyPending(state));
  CHECK(state.camToolpaths[0].pending);
  CHECK(SameMoves(state.camToolpaths[0], ref[0])); // the previous, shown
  // …and a synchronous caller settles: joins, computes, regenerates.
  ui::SettleCamToolpaths(state);
  CHECK_FALSE(AnyPending(state));
  CHECK_FALSE(ui::BackgroundJobRunning(state, "cam"));
  CHECK(SameMoves(state.camToolpaths[0], ref[0]));

  // Cancel: what was waiting says so; what was cutting lands and is cached,
  // and lands WITHOUT queueing the rest again.
  state.camAdaptiveCache.Clear();
  ui::RefreshCamToolpaths(state);
  REQUIRE(AnyPending(state));
  REQUIRE(ui::BackgroundJobRunning(state, "cam"));
  ui::CancelCamPasses(state);
  CHECK_FALSE(AnyPending(state));
  CHECK(state.camToolpaths[0].error.find("cancelled") != std::string::npos);
  CHECK(state.camAdaptiveQueue.empty());
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "cam"); });
  CHECK_FALSE(AnyPending(state));
  CHECK(state.camAdaptiveQueue.empty());
  CHECK(state.camAdaptiveCache.Size() == 1); // the pass that was cutting
  // The next Generate queues the rest again.
  ui::RefreshCamToolpaths(state);
  CHECK(AnyPending(state));
  PumpUntil(state, [&] { return !AnyPending(state); });
  CHECK(SameMoves(state.camToolpaths[0], ref[0]));
}

TEST_CASE("a pass is keyed on the job, not on which setup the tab shows",
          "[actions][cam][jobs]") {
  // docs/ui/long-operations.md#cam-toolpath-passes: a parked cam_toolpath
  // queues its passes as soon as it selects the job, before the tab shows
  // any setup; the tab then shows one. With the shown setup in the key,
  // every pass was owed again under the second key and cut twice -- the
  // chess knights' cam_toolpath took 286 s for 131 s of passes.
  if (!cam::AdaptiveAvailable())
    return;
  ui::AppState state = MakeHeadlessState();
  Document& doc = *state.document;
  const uint64_t block = AddBox(doc, glm::vec3(0, 0, 0), 40, 30, 20);
  const uint64_t voidId = AddBox(doc, glm::vec3(10, 8, 12), 20, 14, 20);
  doc.AddFeature(std::make_unique<BooleanFeature>("Pocket", block, voidId,
                                                  BooleanOp::Subtract));
  doc.Regenerate();
  ui::CreateJobForPart(state, state.parts[state.activePart].id);
  REQUIRE(state.job != nullptr);
  cam::Setup& setup = state.job->AddSetup("Job");
  cam::Tool tool;
  tool.number = 1;
  tool.diameter = 6.0;
  tool.feedCut = 600.0;
  tool.feedPlunge = 200.0;
  setup.tools.push_back(tool);
  setup.safeZ = cam::DeriveSafeZ(setup, ui::JobBodies(state));
  const ElementRef floor = UpFaceAtZ(ui::JobBodies(state), 12.0);
  REQUIRE(floor.IsSet());
  cam::Operation op =
      cam::DeriveOperation(setup, ui::JobBodies(state), cam::OpType::Pocket,
                           ui::TargetFor(state, floor))
          .op;
  op.id = state.job->AllocateId();
  op.type = cam::OpType::Adaptive;
  setup.operations.push_back(op);

  state.camActiveSetup = 0; // the tab shows no setup yet
  REQUIRE(ui::QueueCamPassesFor(state, setup));
  const size_t queued = state.camPassBatchTotal;
  REQUIRE(queued >= 2);
  state.camActiveSetup = setup.id; // ...and now it does
  CHECK(ui::QueueCamPassesFor(state, setup));
  CHECK(state.camPassBatchTotal == queued); // nothing owed twice
  PumpUntil(state, [&] { return !ui::CamPassesBusy(state); });
  CHECK_FALSE(ui::QueueCamPassesFor(state, setup)); // all of it landed
  CHECK(state.camAdaptiveCache.Size() == queued);
}
#endif // HAVE_CAM

TEST_CASE(
    "Drawing layout edits reuse model projection and keep geometry scaled",
    "[actions][drawing][hlr-cache]") {
  auto state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0), 40, 30, 20);
  const auto part = state.parts[state.activePart].id;
  ui::AddDrawing(state, "Sheet");
  DrawingView view;
  view.sourceDocId = part;
  const auto id = state.drawing->AddView(view);
  ui::UpdateDrawingRendersNow(state);
  const auto before = state.drawingRenders.at(id);
  REQUIRE(before.hasGeometry);
  REQUIRE(before.projectionStats.selfCalls == 1);
  auto* edited = state.drawing->FindView(id);
  REQUIRE(edited);
  edited->position = {100, 80};
  edited->scale = 0.5;
  state.drawing->BumpVersion();
  ui::UpdateDrawingRendersNow(state);
  const auto& after = state.drawingRenders.at(id);
  REQUIRE(after.hasGeometry);
  CHECK(after.projectionStats.projectionHit);
  CHECK(after.projectionStats.selfCalls == 0);
  CHECK(glm::length((after.bboxMax - after.bboxMin) -
                    0.5 * (before.bboxMax - before.bboxMin)) < 1e-8);
  DrawingNote note;
  note.text = "Cached sheet";
  state.drawing->AddNote(note);
  ui::UpdateDrawingRendersNow(state);
  CHECK(state.drawingRenders.at(id).projectionStats.projectionHit);
}

TEST_CASE(
    "Drawing cache notices a nested part edit without a root version bump",
    "[actions][drawing][hlr-cache]") {
  auto state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0), 10, 10, 10);
  const auto partId = state.parts[0].id;
  const auto sub = ui::AddAssembly(state, "Sub");
  Occurrence leaf;
  leaf.partId = partId;
  state.assembly->AddOccurrence(leaf);
  const auto top = ui::AddAssembly(state, "Top");
  Occurrence child;
  child.partId = state.parts[sub].id;
  child.refKind = OccurrenceRef::Assembly;
  state.assembly->AddOccurrence(child);
  const auto topId = state.parts[top].id;
  ui::AddDrawing(state, "Sheet");
  DrawingView view;
  view.sourceDocId = topId;
  const auto id = state.drawing->AddView(view);
  ui::UpdateDrawingRendersNow(state);
  REQUIRE(state.drawingRenders.at(id).hasGeometry);
  const auto rootVersion = state.parts[top].assembly->Version();
  REQUIRE(state.parts[0].doc);
  AddBox(*state.parts[0].doc, {40, 0, 0}, 10, 10, 10);
  CHECK(state.parts[top].assembly->Version() == rootVersion);
  ui::UpdateDrawingRendersNow(state);
  const auto& result = state.drawingRenders.at(id);
  REQUIRE(result.hasGeometry);
  CHECK_FALSE(result.projectionStats.projectionHit);
  CHECK_THAT(result.bboxMax.x - result.bboxMin.x, WithinAbs(50, 1e-8));
}

// ---------------------------------------------------------------------------
// An EMPTY sketch has no constraint status
//
// The first outside tester (docs/ui/tool-sessions.md#sketch-sessions) opened a
// sketch, drew nothing, and the app told him it was "Fully defined". The solver
// was not wrong -- an empty system has no free parameters, so zero degrees of
// freedom is the arithmetic truth -- but that pill answers "am I done
// constraining?", and answering "yes" before there is anything to constrain is
// the app being confidently wrong about geometry it does not have.
// ---------------------------------------------------------------------------

TEST_CASE("an empty sketch reports no DOF status at all", "[actions][sketch]") {
  ui::AppState state = MakeHeadlessState();
  state.document->AddFeature(
      std::make_unique<SketchFeature>("Sketch", SketchPlane(PlaneType::XY)));
  SketchFeature* sk = dynamic_cast<SketchFeature*>(
      state.document->GetFeature(state.document->FeatureCount() - 1));
  REQUIRE(sk != nullptr);
  state.sketchEdit.activeSketchId = sk->GetId();
  REQUIRE(state.sketchEdit.IsEditing());

  ui::UpdateSketchStatus(state);
  CHECK(state.sketchEdit.dof == -1); // -1 = no status, NOT "fully defined"

  // One line, both endpoints free: now there is something to report, and it
  // is four degrees of freedom rather than silence.
  sk->AddEntity(sketch::Line{{0, 0}, {2, 0}});
  ui::UpdateSketchStatus(state);
  CHECK(state.sketchEdit.dof == 4);
}

// The label beside a boundary-condition glyph says the value AND its unit,
// scaled to read: a 1200 N force is "1.2 kN", a 0.02 MPa pressure "20 kPa".
// A label with the raw stored number ("1200", "0.02") is the panel again.
TEST_CASE("Simulation glyph labels carry a value and a unit", "[sim][ui]") {
  fem::Load l;
  l.type = fem::LoadType::Fixed;
  CHECK(ui::SimulationLoadLabel(l) == "fixed");
  l.type = fem::LoadType::Force;
  l.magnitude = 350.0;
  CHECK(ui::SimulationLoadLabel(l) == "350 N");
  l.magnitude = 1200.0;
  CHECK(ui::SimulationLoadLabel(l) == "1.2 kN");
  l.type = fem::LoadType::Pressure;
  l.magnitude = 0.5;
  CHECK(ui::SimulationLoadLabel(l) == "0.5 MPa");
  l.magnitude = 0.02;
  CHECK(ui::SimulationLoadLabel(l) == "20 kPa");
  // The tree's row says it the same way as the viewport's label.
  CHECK(ui::SimLoadTail(l) == "20 kPa");
  l.type = fem::LoadType::Force;
  l.magnitude = 1200.0;
  CHECK(ui::SimLoadTail(l) == "1.2 kN");
  l.type = fem::LoadType::Pressure;
  l.magnitude = 0.0;
  CHECK(ui::SimulationLoadLabel(l) == "0 MPa");
  CHECK(ui::SimulationGravityLabel(glm::dvec3(0.0, 0.0, -9.81)) ==
        "g 9.81 m/s^2");
}

#ifdef HAVE_CAM
// The job's undo guard records on an edit COUNTER, not on the job's content
// serialized twice a frame (docs/cam/gui.md#undo). So every edit must move
// it and nothing a frame reads may: a read that bumped it would put a step on
// the stack every frame, an edit that did not would not undo.
TEST_CASE("a job edit bumps the edit counter and a draw does not",
          "[actions][cam]") {
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0, 0, 0), 40, 30, 20);
  state.document->Regenerate();
  const uint64_t partId = state.parts[state.activePart].id;
  ui::CreateJobForPart(state, partId);
  REQUIRE(state.job != nullptr);
  cam::Setup& setup = state.job->AddSetup("Job");
  const uint64_t setupId = setup.id;
  state.camActiveSetup = setupId;
  cam::Tool spare = setup.tools.front();
  spare.number = 7;
  setup.tools.push_back(spare);
  cam::Operation op;
  op.id = state.job->AllocateId();
  op.name = "Outline";
  op.type = cam::OpType::Profile;
  op.toolNumber = setup.tools.front().number;
  setup.operations.push_back(op);
  const auto undoDepth = [&] { return state.jobHistory.undo.size(); };

  // What a frame reads: the bodies, laid out, the render key, the stock and
  // the camera's bounds. None of it is an edit.
  const uint64_t before = state.jobEdits;
  (void)ui::JobBodies(state);
  (void)ui::JobPlacedBodies(state);
  (void)ui::JobRenderVersion(state);
  (void)ui::ActiveCamSetup(state);
  glm::dvec3 lo(0.0), hi(0.0);
  CHECK(ui::CamStockBox(state, lo, hi));
  glm::vec3 fLo(0.0f), fHi(0.0f);
  CHECK(ui::VisibleSceneBounds(state, fLo, fHi));
  // ...and the stock is in what a fit frames, not only the parts.
  CHECK(fLo.x <= static_cast<float>(lo.x) + 1e-3f);
  CHECK(fHi.z >= static_cast<float>(hi.z) - 1e-3f);
  CHECK(state.jobEdits == before);
  {
    ui::JobUndoGuard idle(state); // a frame that edits nothing
  }
  CHECK(undoDepth() == 0);

  // An edit bumps it, and the guard around it records one step.
  {
    ui::JobUndoGuard guard(state);
    state.job->FindSetup(setupId)->safeZ.value += 5.0;
    ui::MarkJobEdited(state);
  }
  CHECK(state.jobEdits == before + 1);
  CHECK(undoDepth() == 1);

  // Deleting under an outer guard -- the panel draws under one -- is ONE
  // step. RemoveCamOperations and RemoveCamTool used to snapshot as well:
  // two Ctrl+Z for one delete.
  {
    ui::JobUndoGuard panel(state);
    CHECK(ui::RemoveCamOperations(state, {op.id}) == 1);
  }
  CHECK(undoDepth() == 2);
  {
    ui::JobUndoGuard panel(state);
    CHECK(ui::RemoveCamTool(state, 7));
  }
  CHECK(undoDepth() == 3);
  CHECK(state.jobEdits > before + 1);
  CHECK(ui::UndoJob(state));
  CHECK(state.job->FindSetup(setupId)->FindTool(7) != nullptr);
  CHECK(ui::UndoJob(state));
  CHECK(state.job->FindSetup(setupId)->operations.size() == 1);

  // The GUI suite's audit: an edit that does not say so is counted, and
  // still recorded.
  ui::ResetJobEditAudit();
  ui::SetJobEditAudit(true);
  const size_t depth = undoDepth();
  {
    ui::JobUndoGuard guard(state);
    state.job->FindSetup(setupId)->name += " renamed"; // no MarkJobEdited
  }
  CHECK(ui::JobEditAuditMisses() == 1);
  CHECK(undoDepth() == depth + 1);
  {
    ui::JobUndoGuard guard(state); // a frame that edits nothing, audited
  }
  CHECK(ui::JobEditAuditMisses() == 1);
  ui::SetJobEditAudit(false);
  ui::ResetJobEditAudit();

  // The RPC guard compares content, so a handler cannot forget.
  {
    ui::JobUndoGuard rpc(state, /*coalesce=*/false, /*compareContent=*/true);
    state.job->FindSetup(setupId)->name += " again";
  }
  CHECK(undoDepth() == depth + 2);
}

// Delete reaches every row the CAM panel lists (docs/ui/selection.md), each
// kind one undo step that brings back what went.
TEST_CASE("the CAM panel's rows are removed as one undo step each",
          "[actions][cam]") {
  ui::AppState state = MakeHeadlessState();
  AddBox(*state.document, glm::vec3(0, 0, 0), 40, 30, 20);
  state.document->Regenerate();
  const uint64_t partId = state.parts[state.activePart].id;
  ui::CreateJobForPart(state, partId);
  REQUIRE(state.job != nullptr);
  cam::Setup& a = state.job->AddSetup("A");
  const uint64_t aId = a.id;
  cam::Fixture clamp;
  clamp.id = state.job->AllocateId();
  clamp.name = "Clamp";
  clamp.box = glm::dvec3(10.0, 10.0, 30.0);
  a.fixtures.push_back(clamp);
  const uint64_t bId = state.job->AddSetup("B").id;
  state.camActiveSetup = aId;
  const uint64_t jobPart = state.job->GetParts().front().id;

  const auto undoDepth = [&] { return state.jobHistory.undo.size(); };
  CHECK(ui::RemoveCamFixtures(state, {clamp.id}) == 1);
  CHECK(state.job->FindSetup(aId)->fixtures.empty());
  CHECK(undoDepth() == 1);
  CHECK(ui::UndoJob(state));
  CHECK(state.job->FindSetup(aId)->fixtures.size() == 1);

  CHECK(ui::RemoveJobParts(state, {jobPart}) == 1);
  CHECK(state.job->GetParts().empty());
  CHECK(ui::UndoJob(state));
  CHECK(state.job->GetParts().size() == 1);

  CHECK(ui::RemoveCamSetups(state, {aId, bId}) == 2);
  CHECK(state.job->GetSetups().empty());
  CHECK(ui::UndoJob(state));
  CHECK(state.job->GetSetups().size() == 2);

  // Unknown ids remove nothing and record nothing.
  const size_t depth = undoDepth();
  CHECK(ui::RemoveCamSetups(state, {987654}) == 0);
  CHECK(ui::RemoveCamTools(state, {99}) == 0);
  CHECK(undoDepth() == depth);
}
#endif // HAVE_CAM

// The primitive ghost's drag snap (docs/ui/tool-sessions.md#primitives): one
// axis at a time, to the reference's centre and, on a face, its outline.
TEST_CASE("a primitive drag snaps to the face's centre and edges",
          "[primitive]") {
  // A 3-wide primitive on a face spanning -5..5 along this axis.
  const auto snap = [](double centre, double capture) {
    return ui::SnapPrimitiveAxis(centre, 1.5, true, -5.0, 5.0, capture);
  };
  CHECK(snap(0.1, 0.2).value == 0.0);
  CHECK(std::string(snap(0.1, 0.2).what) == "centre");
  CHECK(snap(3.4, 0.2).value == 3.5); // its side flush with the +edge
  CHECK(std::string(snap(3.4, 0.2).what) == "flush");
  CHECK(snap(-4.9, 0.2).value == -5.0); // its centre on the -edge line
  CHECK(std::string(snap(-4.9, 0.2).what) == "on edge");
  CHECK(snap(1.0, 0.2).value == 1.0); // free between them
  CHECK(std::string(snap(1.0, 0.2).what).empty());
  CHECK(snap(0.1, 0.0).value == 0.1); // Ctrl: no capture, no snap
  // A plane has no outline: only its origin.
  CHECK(ui::SnapPrimitiveAxis(3.4, 1.5, false, 0.0, 0.0, 0.2).value == 3.4);
}

// ---------------------------------------------------------------------------
// Drawing projection off the frame
// (docs/drawings/README.md#projection-off-the-frame): the `drawing` job's
// headless twins, pumping the registry as the --headless loop does.
// ---------------------------------------------------------------------------

namespace {

// A part of two boxes, one bored, and a drawing tab of its front and top
// views, not projected. The drawing is the active tab; returns the part's
// slot index and the two view ids.
struct SheetFixture {
  size_t part = 0, sheet = 0;
  uint64_t front = 0, top = 0;
};
SheetFixture TwoViewSheet(ui::AppState& state) {
  SheetFixture f;
  f.part = static_cast<size_t>(state.activePart);
  AddBox(*state.document, glm::vec3(0), 40, 30, 20);
  AddBox(*state.document, glm::vec3(60, 0, 0), 20, 20, 30);
  const uint64_t partId = state.parts[f.part].id;
  f.sheet = ui::AddDrawing(state, "Sheet");
  DrawingView v;
  v.sourceDocId = partId;
  v.name = "front";
  v.orientation = ViewOrientation::Front;
  v.position = {150, 150};
  f.front = state.drawing->AddView(v);
  v.name = "top";
  v.orientation = ViewOrientation::Top;
  v.position = {150, 60};
  f.top = state.drawing->AddView(v);
  return f;
}

void PumpDrawing(ui::AppState& state) {
  PumpUntil(state, [&] { return !ui::BackgroundJobRunning(state, "drawing"); });
  ui::PollBackgroundJobs(state);
}

void SameSheetCurves(const drawing::SheetView& a, const drawing::SheetView& b) {
  REQUIRE(a.curves.size() == b.curves.size());
  for (size_t i = 0; i < a.curves.size(); ++i) {
    CHECK(a.curves[i].kind == b.curves[i].kind);
    CHECK(a.curves[i].visible == b.curves[i].visible);
    CHECK(a.curves[i].edge.name == b.curves[i].edge.name);
    CHECK(a.curves[i].points == b.curves[i].points);
  }
}

} // namespace

TEST_CASE("a drawing job lands the sheet UpdateDrawingRendersNow draws",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  REQUIRE(state.drawingDeferProjection); // the app's default
  ui::RequestDrawingUpdate(state);
  // Asked for, not done: the frame went on.
  CHECK(ui::BackgroundJobRunning(state, "drawing"));
  CHECK(ui::DrawingViewProjecting(state, f.front));
  CHECK(ui::DrawingViewProjecting(state, f.top));
  // A view with nothing to show yet has a placeholder at its bounds.
  glm::dvec2 lo, hi;
  CHECK(ui::DrawingPlaceholderBox(state, *state.drawing->FindView(f.front), lo,
                                  hi));
  PumpDrawing(state);
  REQUIRE_FALSE(ui::BackgroundJobRunning(state, "drawing"));
  CHECK_FALSE(ui::DrawingViewProjecting(state, f.front));
  const auto front = state.drawingRenders.at(f.front);
  const auto top = state.drawingRenders.at(f.top);
  REQUIRE(front.hasGeometry);
  REQUIRE(top.hasGeometry);
  CHECK(front.error.empty());

  // The same sheet, projected inline from nothing.
  state.drawingProjectionCache.Clear();
  state.drawingProjections = {};
  state.drawingRenders.clear();
  ui::UpdateDrawingRendersNow(state);
  SameSheetCurves(state.drawingRenders.at(f.front), front);
  SameSheetCurves(state.drawingRenders.at(f.top), top);
}

TEST_CASE("a drawing job that lands after a tab switch writes its own tab",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::RequestDrawingUpdate(state);
  REQUIRE(ui::BackgroundJobRunning(state, "drawing"));
  ui::SetActivePart(state, f.part); // away, while it projects
  PumpDrawing(state);
  // Kept by the stashed drawing tab, not by the part on screen.
  const ui::PartSlot& sheet = state.parts[f.sheet];
  CHECK(sheet.drawingProjections.kept.contains(f.front));
  CHECK(sheet.drawingProjections.kept.contains(f.top));
  CHECK(state.drawingProjections.kept.empty());
  CHECK(state.drawingRenders.empty());
  // Back on it: drawn from what landed, nothing projects again.
  ui::SetActivePart(state, f.sheet);
  CHECK_FALSE(ui::BackgroundJobRunning(state, "drawing"));
  REQUIRE(state.drawingRenders.contains(f.front));
  CHECK(state.drawingRenders.at(f.front).hasGeometry);
  CHECK(state.drawingRenders.at(f.top).hasGeometry);
}

TEST_CASE("a drawing job whose source moved while it ran lands stale",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::RequestDrawingUpdate(state);
  REQUIRE(ui::BackgroundJobRunning(state, "drawing"));
  // The part grows a third box while its views project.
  AddBox(*state.parts[f.part].doc, glm::vec3(0, 50, 0), 10, 10, 10);
  PumpDrawing(state);
  const auto& front = state.drawingRenders.at(f.front);
  CHECK(front.hasGeometry);
  // Drawn as it was projected, and marked stale: projection stays explicit.
  CHECK(front.solvedSourceVersion !=
        ui::DrawingSourceVersion(state, state.parts[f.part].id));
}

TEST_CASE("a drawing projection out of its budget keeps the last geometry",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::UpdateDrawingRendersNow(state);
  const auto before = state.drawingRenders.at(f.front);
  REQUIRE(before.hasGeometry);
  AddBox(*state.parts[f.part].doc, glm::vec3(0, 50, 0), 10, 10, 10);
  // A budget already spent stops the run before its first view: what the
  // sheet showed stays, saying why it was not brought up to date.
  ui::RequestDrawingUpdate(state, 1e-9);
  PumpDrawing(state);
  const auto& after = state.drawingRenders.at(f.front);
  CHECK(after.hasGeometry);
  CHECK(after.error.find("time budget") != std::string::npos);
  SameSheetCurves(after, before);
  // A later update without one projects it.
  ui::RequestDrawingUpdate(state);
  PumpDrawing(state);
  CHECK(state.drawingRenders.at(f.front).error.empty());
  CHECK(state.drawingRenders.at(f.front).projectionStats.selfCalls > 0);
}

TEST_CASE("a cancelled drawing projection says so and resumes",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::RequestDrawingUpdate(state);
  ui::CancelDrawingJob(state);
  const uint64_t cancels = state.drawingJobCancellations;
  PumpDrawing(state);
  CHECK(state.drawingJobCancellations == cancels + 1);
  // A view that had landed before the cancel keeps what it landed; one that
  // had not says it was cancelled and keeps its placeholder.
  for (const uint64_t id : {f.front, f.top}) {
    const auto& sv = state.drawingRenders.at(id);
    if (sv.hasGeometry)
      continue;
    CHECK(sv.error.find("projection cancelled") != std::string::npos);
    glm::dvec2 lo, hi;
    CHECK(
        ui::DrawingPlaceholderBox(state, *state.drawing->FindView(id), lo, hi));
  }
  ui::RequestDrawingUpdate(state);
  PumpDrawing(state);
  CHECK(state.drawingRenders.at(f.front).hasGeometry);
  CHECK(state.drawingRenders.at(f.top).hasGeometry);
}

TEST_CASE("a view moved on the sheet is assembled again, not projected",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::RequestDrawingUpdate(state);
  PumpDrawing(state);
  const auto before = state.drawingRenders.at(f.front);
  DrawingView* v = state.drawing->FindView(f.front);
  v->scale = 0.5;
  v->rotationDeg = 90.0;
  state.drawing->BumpVersion();
  ui::ReassembleDrawingViews(state);
  // No job, no HLR: the kept projection, turned and scaled.
  CHECK_FALSE(ui::BackgroundJobRunning(state, "drawing"));
  const auto& after = state.drawingRenders.at(f.front);
  REQUIRE(after.hasGeometry);
  CHECK(after.projectionStats.projectionHit);
  CHECK(after.projectionStats.selfCalls == 0);
  CHECK(after.projectionStats.pairCalls == 0);
  const glm::dvec2 sb = before.bboxMax - before.bboxMin;
  const glm::dvec2 sa = after.bboxMax - after.bboxMin;
  CHECK_THAT(sa.x, WithinAbs(0.5 * sb.y, 1e-6)); // a quarter turn
  CHECK_THAT(sa.y, WithinAbs(0.5 * sb.x, 1e-6));
}

TEST_CASE("an added view is placed by its projection once it lands",
          "[actions][drawing][jobs]") {
  ui::AppState state = MakeHeadlessState();
  const SheetFixture f = TwoViewSheet(state);
  ui::UpdateDrawingRendersNow(state);
  DrawingView v;
  v.sourceDocId = state.parts[f.part].id;
  v.name = "right";
  v.orientation = ViewOrientation::Right;
  v.scale = 0.0; // choose one
  const size_t undo = state.drawingHistory.undo.size();
  const uint64_t id = ui::AddDrawingViewPlaced(state, v);
  CHECK(ui::DrawingViewProjecting(state, id));
  PumpDrawing(state);
  const auto& sv = state.drawingRenders.at(id);
  REQUIRE(sv.hasGeometry);
  // Clear of the views already there, and one undo step for all of it.
  for (const uint64_t other : {f.front, f.top}) {
    const auto& o = state.drawingRenders.at(other);
    const bool apart = sv.bboxMax.x < o.bboxMin.x ||
                       o.bboxMax.x < sv.bboxMin.x ||
                       sv.bboxMax.y < o.bboxMin.y || o.bboxMax.y < sv.bboxMin.y;
    CHECK(apart);
  }
  CHECK(state.drawingHistory.undo.size() == undo + 1);
  CHECK(state.drawing->FindView(id)->scale > 0.0);
}

// ---- Saved projections (docs/drawings/README.md#saved-projections) --------

namespace {
size_t HlrCalls(const drawing::SheetView& sv) {
  return static_cast<size_t>(sv.projectionStats.selfCalls +
                             sv.projectionStats.pairCalls);
}
} // namespace

TEST_CASE("a saved drawing reopens drawn from its saved projections",
          "[actions][drawing][io]") {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "designer_saved_projection";
  fs::remove_all(dir);
  std::map<uint64_t, size_t> curves;
  uint64_t front = 0, top = 0;
  {
    ui::AppState state = MakeHeadlessState();
    const SheetFixture f = TwoViewSheet(state);
    front = f.front;
    top = f.top;
    ui::UpdateDrawingRendersNow(state);
    for (const uint64_t id : {front, top}) {
      REQUIRE(state.drawingRenders.at(id).hasGeometry);
      REQUIRE(HlrCalls(state.drawingRenders.at(id)) > 0);
      curves[id] = state.drawingRenders.at(id).curves.size();
    }
    std::string error;
    REQUIRE(ui::SaveProject(state, dir.string(), &error));
  }
  // Beside each view's file: its projection's json and bin.
  size_t projectionFiles = 0;
  for (const auto& e : fs::recursive_directory_iterator(dir))
    projectionFiles +=
        e.path().filename().string().find(".projection.") != std::string::npos;
  CHECK(projectionFiles == 4);

  SECTION("unchanged, every view is installed with no HLR") {
    ui::AppState state;
    std::string error;
    REQUIRE(ui::OpenProject(state, dir.string(), &error));
    REQUIRE(state.drawing != nullptr); // saved on the drawing tab
    PumpDrawing(state);
    for (const uint64_t id : {front, top}) {
      const auto& sv = state.drawingRenders.at(id);
      INFO("view " << id);
      CHECK(sv.hasGeometry);
      CHECK(sv.error.empty());
      CHECK(HlrCalls(sv) == 0);
      CHECK(sv.curves.size() == curves[id]);
    }
  }
  SECTION("a foreign input hash is projected again, not refused") {
    for (const auto& e : fs::recursive_directory_iterator(dir)) {
      if (e.path().filename().string().find("-top.projection.json") ==
          std::string::npos)
        continue;
      nlohmann::json j;
      std::ifstream(e.path()) >> j;
      j["input_hash"] = "0x0000000000000001";
      std::ofstream(e.path()) << j.dump();
    }
    ui::AppState state;
    std::string error;
    REQUIRE(ui::OpenProject(state, dir.string(), &error));
    PumpDrawing(state);
    CHECK(HlrCalls(state.drawingRenders.at(front)) == 0);
    CHECK(HlrCalls(state.drawingRenders.at(top)) > 0);
    CHECK(state.drawingRenders.at(top).hasGeometry);
    CHECK(state.drawingRenders.at(top).error.empty());
  }
  SECTION("an edited part misses only the views that draw it") {
    ui::AppState state;
    std::string error;
    REQUIRE(ui::OpenProject(state, dir.string(), &error));
    PumpDrawing(state);
    // A second part on the sheet, saved, then the first part edited before
    // the next open's projection: its views project, the other's install.
    const size_t sheet = static_cast<size_t>(state.activePart);
    const size_t other = ui::AddPart(state, "Other");
    AddBox(*state.document, glm::vec3(0), 15, 15, 15);
    const uint64_t otherId = state.parts[other].id;
    ui::SetActivePart(state, sheet);
    DrawingView v;
    v.sourceDocId = otherId;
    v.name = "other";
    v.position = {300, 150};
    const uint64_t otherView = state.drawing->AddView(v);
    ui::UpdateDrawingRendersNow(state);
    REQUIRE(ui::SaveProject(state, dir.string(), &error));

    ui::AppState again;
    REQUIRE(ui::OpenProject(again, dir.string(), &error));
    PumpDrawing(again);
    for (const uint64_t id : {front, top, otherView})
      CHECK(HlrCalls(again.drawingRenders.at(id)) == 0);
    // The first part moves on: only its two views project.
    size_t partSlot = 0;
    for (size_t i = 0; i < again.parts.size(); ++i)
      if (again.parts[i].kind == ui::DocKind::Part &&
          again.parts[i].id != otherId)
        partSlot = i;
    AddBox(*again.parts[partSlot].doc, glm::vec3(0, 60, 0), 5, 5, 5);
    ui::UpdateDrawingRendersNow(again);
    CHECK(HlrCalls(again.drawingRenders.at(front)) > 0);
    CHECK(HlrCalls(again.drawingRenders.at(top)) > 0);
    CHECK(HlrCalls(again.drawingRenders.at(otherView)) == 0);
  }
  fs::remove_all(dir);
}

namespace {

ElementRef FindFaceNear(const Document& doc, const glm::dvec3& normal,
                        const glm::dvec3& point, double tol = 0.25) {
  for (const Body& b : doc.GetBodies()) {
    for (const auto& [idx, name] : b.elementMap.names) {
      auto info = Measure::DescribeFaceAt(b, idx);
      if (!info)
        continue;
      if (glm::dot(info->normal, normal) > 0.9 &&
          glm::length(info->centroid - point) < tol)
        return ElementRef{b.createdBy, name};
    }
  }
  return {};
}

ElementRef FindLineEdgeNear(const Document& doc, const glm::dvec3& a,
                            const glm::dvec3& b, double tol = 0.25) {
  const glm::dvec3 mid = 0.5 * (a + b);
  for (const Body& body : doc.GetBodies()) {
    for (const auto& [idx, name] : body.elementMap.edgeNames) {
      auto info = Measure::DescribeEdgeAt(body, idx);
      if (!info || info->kind != "line")
        continue;
      if (glm::length(info->midpoint - mid) < tol)
        return ElementRef{body.createdBy, name};
    }
  }
  return {};
}

int CountFeaturesOfType(const Document& doc, const std::string& type) {
  int count = 0;
  for (const auto& f : doc.GetFeatures()) {
    if (f && f->TypeName() == type)
      ++count;
  }
  return count;
}

uint64_t AddPlainPlatePart(ui::AppState& state, const std::string& name,
                           double w, double d, double thickness) {
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  AddBox(*state.document, glm::vec3(0.0f), w, d, thickness);
  return state.parts[tab].id;
}

Document* FindPartDoc(ui::AppState& state, uint64_t partId) {
  for (size_t i = 0; i < state.parts.size(); ++i) {
    if (state.parts[i].id == partId) {
      return static_cast<int>(i) == state.activePart && state.document
                 ? state.document.get()
                 : state.parts[i].doc.get();
    }
  }
  return nullptr;
}

size_t TabIndexByName(const ui::AppState& state, const std::string& name) {
  for (size_t i = 0; i < state.parts.size(); ++i) {
    if (state.parts[i].name == name)
      return i;
  }
  return 0;
}

} // namespace

TEST_CASE("fit_fastener through drills plain stack and matches rim fit",
          "[actions][parts][attachment]") {
  ui::AppState state = MakeHeadlessState();
  const uint64_t lowerId = AddPlainPlatePart(state, "Lower", 60.0, 60.0, 10.0);
  const uint64_t upperId = AddPlainPlatePart(state, "Upper", 60.0, 60.0, 10.0);

  const size_t asmTab = ui::AddAssembly(state, "Stack");
  ui::SetActivePart(state, asmTab);
  const auto place = [&](uint64_t partId, const char* name, float z,
                         bool fixed) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = fixed;
    occ.position = glm::vec3(0.0f, 0.0f, z);
    return state.assembly->AddOccurrence(occ);
  };
  const uint64_t lo = place(lowerId, "Lower", 0.0f, true);
  const uint64_t up = place(upperId, "Upper", 10.0f, false);

  ui::ThroughPick pick;
  pick.occurrence = up;
  pick.atMm = glm::dvec3(30.0, 30.0, 20.0);
  pick.holes = "require";

  ui::FastenerRequest req;
  req.standard = "iso4762";
  req.size = "M6";
  req.nut = "iso4032";
  req.dryRun = true;

  // Without holes: require refuses and names the first layer without a hole.
  ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
  CHECK_FALSE(fit.ok);
  CHECK(fit.why.find("Upper") != std::string::npos);

  // dry_run with holes: "drill" plans both layers without mutating parts.
  pick.holes = "drill";
  fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  REQUIRE(fit.layers.size() == 2);
  CHECK(fit.layers[0].status == "drill");
  CHECK(fit.layers[1].status == "drill");
  CHECK_THAT(fit.grip, WithinAbs(25.2, 1e-3));
  CHECK(fit.length >= 25.0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "Hole") == 0);

  // A call that fails after it drilled both parts and placed the screw --
  // its nut refused -- takes all of it back: no hole, no part, no step.
  req.dryRun = false;
  req.washerUnderHead = true;
  req.washerUnderNut = true;
  const size_t stepsBefore = state.assemblyHistory.undo.size();
  ui::testing::FailFastenerPlacementAfter(2);
  fit = ui::FitFastenerThrough(state, pick, req);
  CHECK_FALSE(fit.ok);
  CHECK(fit.placed.empty());
  CHECK(state.assembly->GetOccurrences().size() == 2);
  CHECK(state.assemblyHistory.undo.size() == stepsBefore);
  CHECK(state.assemblyHistory.redo.empty());
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "Hole") == 0);

  // Commit places hardware, drills both parts, creates a Bolted mate, and
  // leaves CheckFasteners clean.
  fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(fit.placed.size() == 4);
  CHECK(fit.mates.size() == 1);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 1);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "Hole") == 1);
  CHECK(ui::CheckFasteners(state).findings.empty());
  CHECK(state.assembly->GetMates().back().bolted);

  // The holes and the hardware are ONE undo step, and one redo.
  ui::GlobalUndo(state);
  CHECK(state.assembly->GetOccurrences().size() == 2);
  CHECK(state.assembly->GetMates().empty());
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "Hole") == 0);
  ui::GlobalRedo(state);
  CHECK(state.assembly->GetOccurrences().size() == 6);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 1);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "Hole") == 1);
  CHECK(ui::CheckFasteners(state).findings.empty());

  // A thickness edit on the single-wall plate keeps its through hole honest.
  {
    Document* upperDoc = FindPartDoc(state, upperId);
    REQUIRE(upperDoc != nullptr);
    auto* box = dynamic_cast<BoxFeature*>(upperDoc->GetFeature(0));
    REQUIRE(box != nullptr);
    box->height = 11.0;
    upperDoc->Regenerate();
    ui::SolveActiveAssembly(state);
  }
  const ui::FastenerReport afterThickness = ui::CheckFasteners(state);
  CHECK(afterThickness.findings.empty());

  // ...and the joint through the point is the one a rim pick on the hole it
  // drilled derives: the same screw, grip, length and pieces. Read at the
  // thickness it was placed at, with the hardware gone so the rim pick sees
  // the bare drilled stack.
  {
    Document* upperDoc = FindPartDoc(state, upperId);
    static_cast<BoxFeature*>(upperDoc->GetFeature(0))->height = 10.0;
    upperDoc->Regenerate();
    ui::SolveActiveAssembly(state);
  }
  for (const uint64_t placed : fit.placed)
    state.assembly->RemoveOccurrence(placed);
  ElementRef rim;
  {
    const Document& upperDoc = *FindPartDoc(state, upperId);
    double top = -1e9;
    for (const Body& body : upperDoc.GetBodies())
      for (const auto& [index, mapped] : body.elementMap.edgeNames) {
        const auto edge = Measure::DescribeEdgeAt(body, index);
        if (edge && edge->kind == "circle" && edge->midpoint.z > top) {
          top = edge->midpoint.z;
          rim = ElementRef{body.createdBy, mapped};
        }
      }
  }
  REQUIRE(rim.IsSet());
  req.dryRun = true;
  const ui::FastenerFit& viaPoint = fit;
  const ui::FastenerFit viaRim =
      ui::FitFastenerToHole(state, ui::RimPick{up, rim}, req);
  INFO(viaRim.why);
  REQUIRE(viaRim.ok);
  CHECK(viaPoint.size == viaRim.size);
  CHECK_THAT(viaPoint.grip, WithinAbs(viaRim.grip, 1e-6));
  CHECK_THAT(viaPoint.length, WithinAbs(viaRim.length, 1e-6));
  REQUIRE(viaPoint.plan.size() == viaRim.plan.size());
  for (size_t i = 0; i < viaPoint.plan.size(); i++) {
    CHECK(viaPoint.plan[i].standard == viaRim.plan[i].standard);
    CHECK(glm::length(viaPoint.plan[i].position - viaRim.plan[i].position) <
          1e-6);
  }
}

TEST_CASE("fit_fastener through round tube, tapped end, and too-small bore",
          "[actions][parts]") {
  ui::AppState state = MakeHeadlessState();

  // Round tube along X: OD 24 mm (R=12), ID 18 mm (R=9), 60 mm long.
  const size_t tubeTab = ui::AddPart(state, "Tube");
  ui::SetActivePart(state, tubeTab);
  {
    Document& d = *state.document;
    d.AddFeature(std::make_unique<CylinderFeature>(
        "Outer", glm::vec3(0.0f), glm::vec3(1, 0, 0), 12.0, 60.0));
    d.AddFeature(std::make_unique<CylinderFeature>(
        "Inner", glm::vec3(-1.0f, 0.0f, 0.0f), glm::vec3(1, 0, 0), 9.0, 62.0));
    d.AddFeature(std::make_unique<BooleanFeature>(
        "Hollow", d.GetFeature(0)->GetId(), d.GetFeature(1)->GetId(),
        BooleanOp::Subtract));
  }
  const uint64_t tubeId = state.parts[tubeTab].id;
  const uint64_t upperId = AddPlainPlatePart(state, "Upper", 60.0, 60.0, 8.0);
  const uint64_t blindBaseId =
      AddPlainPlatePart(state, "BlindBase", 60.0, 60.0, 20.0);
  const DrilledPlate smallBore =
      MakePlate(state, "SmallBore", 10.0, 5.5, -1.0, 0.0);

  ui::SetActivePart(state, ui::AddAssembly(state, "Shop"));
  const auto placeAt = [&](uint64_t partId, const char* name, glm::vec3 pos) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = true;
    occ.position = pos;
    return state.assembly->AddOccurrence(occ);
  };

  // 1. Round tube: two wall passes become ONE bounded Hole feature.
  const uint64_t tubeOcc = placeAt(tubeId, "Tube", glm::vec3(0.0f));
  {
    ui::ThroughPick pick;
    pick.occurrence = tubeOcc;
    pick.atMm = glm::dvec3(30.0, 0.0, 12.0);
    pick.direction = glm::dvec3(0.0, 0.0, -1.0);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    req.nut = "iso4032";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    INFO(fit.why << " / " << fit.summary);
    REQUIRE(fit.ok);
    REQUIRE(fit.layers.size() == 1);
    CHECK(fit.layers[0].passes == 2);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, tubeId), "Hole") == 1);
    CHECK(ui::CheckFasteners(state).findings.empty());
  }

  // 2. Last layer without a nut is tapped and screw length snaps down inside.
  state.assembly->RemoveOccurrence(tubeOcc);
  const uint64_t blindOcc =
      placeAt(blindBaseId, "BlindBase", glm::vec3(0.0f, 0.0f, 0.0f));
  const uint64_t upperOcc =
      placeAt(upperId, "Upper", glm::vec3(0.0f, 0.0f, 20.0f));
  {
    ui::ThroughPick pick;
    pick.occurrence = upperOcc;
    pick.atMm = glm::dvec3(30.0, 30.0, 28.0);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    // No nut -> tapped last layer.
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    INFO(fit.why << " / " << fit.summary);
    REQUIRE(fit.ok);
    REQUIRE(fit.layers.size() == 2);
    CHECK_FALSE(fit.layers[0].tapped);
    CHECK(fit.layers[1].tapped);
    CHECK(fit.length < 28.0);
    CHECK(ui::CheckFasteners(state).findings.empty());
  }

  // 3. Existing bore on the axis too small for requested size is refused
  // naming it and drills nothing new on the upper plate.
  state.assembly->RemoveOccurrence(blindOcc);
  state.assembly->RemoveOccurrence(upperOcc);
  placeAt(smallBore.partId, "SmallBore", glm::vec3(15.0f, 0.0f, 0.0f));
  const uint64_t upOverSmall =
      placeAt(upperId, "Upper", glm::vec3(-30.0f, -30.0f, 10.0f));
  const int upperHolesBefore =
      CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole");
  {
    ui::ThroughPick pick;
    pick.occurrence = upOverSmall;
    pick.atMm = glm::dvec3(15.0, 0.0, 18.0);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M8";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    INFO(fit.why);
    CHECK_FALSE(fit.ok);
    CHECK(fit.why.find("SmallBore") != std::string::npos);
    CHECK(fit.why.find("5.5") != std::string::npos);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") ==
          upperHolesBefore);
  }
}

// A pedal's pivot: clevis, pedal, clevis, all undrilled, and on the same line
// further on another part's own bore, too small for the bolt. The far clevis
// has no rim to pick until the call has drilled it.
TEST_CASE("fit_fastener through ends at a point before the far layer is "
          "drilled",
          "[actions][parts]") {
  ui::AppState state = MakeHeadlessState();
  const uint64_t plateId = AddPlainPlatePart(state, "Plate", 60.0, 60.0, 8.0);
  const DrilledPlate small = MakePlate(state, "Brake", 10.0, 5.5, -1.0, 0.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Pedals"));
  const auto placeAt = [&](uint64_t partId, const char* name, glm::vec3 pos) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = true;
    occ.position = pos;
    return state.assembly->AddOccurrence(occ);
  };
  // on the line x 15, y 0, down from z 50: 50..42, 40..32, 30..22, then the
  // small bore from 0 to -10
  const uint64_t near =
      placeAt(plateId, "Near", glm::vec3(-15.0f, -30.0f, 42.0f));
  placeAt(plateId, "Pedal", glm::vec3(-15.0f, -30.0f, 32.0f));
  placeAt(plateId, "Far", glm::vec3(-15.0f, -30.0f, 22.0f));
  placeAt(small.partId, "Brake", glm::vec3(15.0f, 0.0f, -10.0f));

  ui::ThroughPick pick;
  pick.occurrence = near;
  pick.atMm = glm::dvec3(15.0, 0.0, 50.0);
  pick.holes = "drill";
  ui::FastenerRequest req;
  req.size = "M8";
  req.nut = "iso4032";
  const auto holes = [&] {
    return CountFeaturesOfType(*FindPartDoc(state, plateId), "Hole");
  };

  // Without an end the call refuses, and says which one would stop it short.
  ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why);
  CHECK_FALSE(fit.ok);
  CHECK(fit.why.find("too small for M8") != std::string::npos);
  CHECK(fit.why.find("far_end {at_mm: [15.00, 0.00, 22.00]}") !=
        std::string::npos);
  CHECK(holes() == 0);

  // A point off the axis, behind the head, or in the middle of a layer is
  // refused; the last says where that layer ends.
  const auto refused = [&](glm::dvec3 at, const char* says) {
    req.farAtMm = at;
    const ui::FastenerFit f = ui::FitFastenerThrough(state, pick, req);
    INFO(f.why);
    CHECK_FALSE(f.ok);
    CHECK(f.why.find(says) != std::string::npos);
    CHECK(holes() == 0);
  };
  refused({25.0, 0.0, 22.0}, "off this fastener's axis");
  refused({15.0, 0.0, 60.0}, "head's side");
  refused({15.0, 0.0, 26.0}, "[15.00, 0.00, 22.00]");

  // The far face, a rounded reading of it, and a point in the gap past it are
  // the same end.
  req.dryRun = true;
  for (const double z : {22.0, 22.4, 21.6, 10.0}) {
    req.farAtMm = glm::dvec3(15.0, 0.0, z);
    fit = ui::FitFastenerThrough(state, pick, req);
    INFO(z << ": " << fit.why);
    REQUIRE(fit.ok);
    REQUIRE(fit.layers.size() == 3);
    CHECK_THAT(fit.layers[2].thicknessMm, WithinAbs(8.0, 1e-3));
  }

  req.dryRun = false;
  req.farAtMm = glm::dvec3(15.0, 0.0, 22.0);
  fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  CHECK(holes() == 1); // one part, placed three times on the axis
  CHECK(fit.mates.size() == 2);
  CHECK(fit.length < 50.0); // it stops short of the brake's bore
  CHECK(ui::CheckFasteners(state).findings.empty());
}

TEST_CASE("fit_fastener through refusals, sheet metal, and shared part",
          "[actions][parts]") {
  ui::AppState state = MakeHeadlessState();

  // Plain plates + bought plate + sheet metal bracket + route fittings.
  const uint64_t plainId = AddPlainPlatePart(state, "Plain", 60.0, 60.0, 8.0);
  const uint64_t boughtId = AddPlainPlatePart(state, "Bought", 60.0, 60.0, 8.0);
  {
    Document* bd = FindPartDoc(state, boughtId);
    partsource::Source src;
    src.kind = partsource::Kind::Bought;
    src.vendor = "Acme";
    src.partNumber = "B-42";
    bd->SetPartSource(src);
  }

  // Sheet metal panel + 90-degree edge flange (has a bend cylinder).
  const size_t sheetTab = ui::AddPart(state, "Bracket");
  ui::SetActivePart(state, sheetTab);
  const uint64_t sheetId = state.parts[sheetTab].id;
  {
    Document& d = *state.document;
    sheet::SheetMetalRules rules;
    rules.material = "aluminum_6061_t6";
    rules.gauge = "1.5mm";
    rules.thickness = 1.5;
    d.SetSheetMetal(rules);
    auto sk = std::make_unique<SketchFeature>(
        "Blank",
        SketchPlane(glm::vec3(0.0f), glm::vec3(0, 0, 1), glm::vec3(1, 0, 0)));
    sk->AddEntity(sketch::Line{{0, 0}, {60, 0}, 1});
    sk->AddEntity(sketch::Line{{60, 0}, {60, 40}, 2});
    sk->AddEntity(sketch::Line{{60, 40}, {0, 40}, 3});
    sk->AddEntity(sketch::Line{{0, 40}, {0, 0}, 4});
    d.AddFeature(std::move(sk));
    const uint64_t skId = d.GetFeature(0)->GetId();
    d.AddFeature(std::make_unique<BaseFlangeFeature>("Base", skId));
    const uint64_t baseId = d.GetFeature(1)->GetId();
    const ElementRef edge =
        FindLineEdgeNear(d, glm::dvec3(0, 40, 1.5), glm::dvec3(60, 40, 1.5));
    REQUIRE(edge.IsSet());
    auto fl = std::make_unique<EdgeFlangeFeature>(
        "Flange", std::vector<ElementRef>{edge}, 20.0, 90.0);
    fl->position = FlangePosition::BendOutside;
    d.AddFeature(std::move(fl));
    REQUIRE(d.GetBodies().size() == 1);
    REQUIRE_FALSE(d.GetBodies()[0].bends.empty());
  }

  // Fitting parts for a route obstacle.
  const size_t fitATab = ui::AddPart(state, "FittingA");
  ui::SetActivePart(state, fitATab);
  const uint64_t fitAId = state.parts[fitATab].id;
  {
    auto pf = std::make_unique<FrameFeature>("Port", FrameKind::Explicit);
    pf->zAxis = glm::dvec3(1, 0, 0);
    pf->xAxis = glm::dvec3(0, 0, 1);
    pf->route = FrameRoute{ExprValue{6.0}, std::nullopt, std::nullopt};
    state.document->AddFeature(std::move(pf));
  }
  const size_t fitBTab = ui::AddPart(state, "FittingB");
  ui::SetActivePart(state, fitBTab);
  const uint64_t fitBId = state.parts[fitBTab].id;
  {
    auto pf = std::make_unique<FrameFeature>("Port", FrameKind::Explicit);
    pf->zAxis = glm::dvec3(-1, 0, 0);
    pf->xAxis = glm::dvec3(0, 0, 1);
    pf->route = FrameRoute{ExprValue{6.0}, std::nullopt, std::nullopt};
    state.document->AddFeature(std::move(pf));
  }

  ui::SetActivePart(state, ui::AddAssembly(state, "Checks"));
  const auto clearAssembly = [&]() {
    auto& routes = state.assembly->GetRoutes();
    while (!routes.empty())
      state.assembly->RemoveRoute(routes.back().id);
    while (!state.assembly->GetMates().empty())
      state.assembly->RemoveMate(state.assembly->GetMates().back().id);
    while (!state.assembly->GetOccurrences().empty())
      state.assembly->RemoveOccurrence(
          state.assembly->GetOccurrences().back().id);
  };
  const auto place = [&](uint64_t partId, const char* name, glm::vec3 pos) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = true;
    occ.position = pos;
    return state.assembly->AddOccurrence(occ);
  };

  // 1. Bought layer in stack refuses and drills nothing on Plain.
  const uint64_t plainOcc = place(plainId, "Plain", glm::vec3(0, 0, 8));
  place(boughtId, "Bought", glm::vec3(0, 0, 0));
  {
    ui::ThroughPick pick;
    pick.occurrence = plainOcc;
    pick.atMm = glm::dvec3(30, 30, 16);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    CHECK_FALSE(fit.ok);
    CHECK(fit.why.find("Bought") != std::string::npos);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, plainId), "Hole") == 0);
  }

  // 2. Route in stack refuses and drills nothing.
  clearAssembly();
  const uint64_t pOverRoute = place(plainId, "Plain", glm::vec3(0, 0, 10));
  const uint64_t fA = place(fitAId, "FitA", glm::vec3(-80, 30, 4));
  const uint64_t fB = place(fitBId, "FitB", glm::vec3(140, 30, 4));
  {
    Route r;
    r.name = "Hose";
    r.kind = RouteKind::Hose;
    r.section.odMm = 8.0;
    r.section.wallMm = 1.5;
    r.section.minBendRadiusMm = 30.0;
    RouteNode n1, n2;
    n1.id = 1;
    n1.name = "A";
    n1.kind = RouteNodeKind::Stop;
    n1.at.occurrenceId = fA;
    n1.at.anchor.frameId = 1;
    n2.id = 2;
    n2.name = "B";
    n2.kind = RouteNodeKind::Stop;
    n2.at.occurrenceId = fB;
    n2.at.anchor.frameId = 1;
    r.nodes = {n1, n2};
    std::string routeErr;
    REQUIRE(ui::AddRoute(state, std::move(r), &routeErr) != 0);
    INFO(routeErr);

    ui::ThroughPick pick;
    pick.occurrence = pOverRoute;
    pick.atMm = glm::dvec3(30, 30, 18);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    CHECK_FALSE(fit.ok);
    CHECK(fit.why.find("Hose") != std::string::npos);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, plainId), "Hole") == 0);
  }

  // 3. Sheet metal panel drills square; picking a bend refuses.
  clearAssembly();
  const uint64_t shOcc = place(sheetId, "Bracket", glm::vec3(0, 0, 0));
  {
    const Document& sd = *FindPartDoc(state, sheetId);
    const Body& sb = sd.GetBodies()[0];
    const auto& bend = sb.bends[0];
    // Find an exact surface point on one of the bend's cylindrical faces.
    glm::dvec3 bendPoint(30.0, bend.axisOrigin.y, bend.axisOrigin.z);
    for (const auto& [idx, name] : sb.elementMap.names) {
      auto info = Measure::DescribeFaceAt(sb, idx);
      if (!info || info->kind != "cylinder" || !info->hasRadius)
        continue;
      const glm::dvec3 rel = info->centroid - bend.axisOrigin;
      const glm::dvec3 radial =
          rel - bend.axisDir * glm::dot(rel, bend.axisDir);
      if (glm::length(radial) > 1e-3) {
        const glm::dvec3 onAxis =
            bend.axisOrigin + bend.axisDir * glm::dot(rel, bend.axisDir);
        bendPoint = onAxis + glm::normalize(radial) * info->radius;
        break;
      }
    }
    ui::ThroughPick bendPick;
    bendPick.occurrence = shOcc;
    bendPick.atMm = bendPoint;
    bendPick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M4";
    req.nut = "iso4032";
    const ui::FastenerFit bendFit =
        ui::FitFastenerThrough(state, bendPick, req);
    INFO(bendFit.why);
    CHECK_FALSE(bendFit.ok);
    CHECK(bendFit.why.find("bend") != std::string::npos);
    CHECK(CountFeaturesOfType(sd, "Hole") == 0);

    ui::ThroughPick panelPick;
    panelPick.occurrence = shOcc;
    panelPick.atMm = glm::dvec3(30, 20, 1.5);
    panelPick.holes = "drill";
    const ui::FastenerFit panelFit =
        ui::FitFastenerThrough(state, panelPick, req);
    INFO(panelFit.why << " / " << panelFit.summary);
    REQUIRE(panelFit.ok);
    CHECK(CountFeaturesOfType(sd, "Hole") == 1);
    CHECK(ui::CheckFasteners(state).findings.empty());
  }

  // 4. Pattern mate across interface refuses drilling into that pattern's
  // layer.
  clearAssembly();
  const uint64_t pAId = AddPlainPlatePart(state, "PatA", 60.0, 60.0, 8.0);
  const uint64_t pBId = AddPlainPlatePart(state, "PatB", 60.0, 60.0, 8.0);
  uint64_t patA = 0, patB = 0;
  for (uint64_t pid : {pAId, pBId}) {
    Document* pd = FindPartDoc(state, pid);
    const ElementRef face =
        FindFaceNear(*pd, glm::dvec3(0, 0, pid == pAId ? 1 : -1),
                     glm::dvec3(30, 30, pid == pAId ? 8 : 0));
    REQUIRE(face.IsSet());
    auto hp = std::make_unique<HolePatternFeature>("Pat");
    hp->face = face;
    hp->points = {{-15.0, 0.0}, {15.0, 0.0}};
    hp->pointExprs.assign(hp->points.size(), Vec2Exprs{});
    pd->AddFeature(std::move(hp));
    if (pid == pAId)
      patA = pd->GetFeatures().back()->GetId();
    else
      patB = pd->GetFeatures().back()->GetId();
  }
  ui::SetActivePart(state, TabIndexByName(state, "Checks"));
  const uint64_t occA = place(pAId, "PatA", glm::vec3(0, 0, 0));
  const uint64_t occB = place(pBId, "PatB", glm::vec3(0, 0, 8));
  {
    ui::PatternPair pair;
    pair.a.occurrenceId = occA;
    pair.a.anchor.patternId = patA;
    pair.b.occurrenceId = occB;
    pair.b.anchor.patternId = patB;
    const ui::PatternMatePlan pplan =
        ui::PlanPatternMates(state, {pair}, false);
    REQUIRE(pplan.ok);
    REQUIRE_FALSE(
        ui::AddPatternMates(state, {pair}, pplan, "Pat", 0.0, "", false)
            .empty());

    ui::ThroughPick pick;
    pick.occurrence = occB;
    pick.atMm = glm::dvec3(30, 30, 16);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    req.nut = "iso4032";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    CHECK_FALSE(fit.ok);
    CHECK(fit.why.find("pattern") != std::string::npos);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, pAId), "Hole") == 0);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, pBId), "Hole") == 0);
  }

  // 5. Same part placed twice: drilled once and reports shared_by.
  clearAssembly();
  const uint64_t dupId = AddPlainPlatePart(state, "DupPlate", 60.0, 60.0, 8.0);
  ui::SetActivePart(state, TabIndexByName(state, "Checks"));
  const uint64_t d1 = place(dupId, "Dup 1", glm::vec3(0, 0, 0));
  const uint64_t d2 = place(dupId, "Dup 2", glm::vec3(0, 0, 8));
  (void)d1;
  {
    ui::ThroughPick pick;
    pick.occurrence = d2;
    pick.atMm = glm::dvec3(30, 30, 16);
    pick.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    req.nut = "iso4032";
    const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
    INFO(fit.why << " / " << fit.summary);
    REQUIRE(fit.ok);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, dupId), "Hole") == 1);
    CHECK_FALSE(fit.sharedBy.empty());
    CHECK(ui::CheckFasteners(state).findings.empty());
  }
}

TEST_CASE("fit_fastener along places row, skips opening, centers narrow face",
          "[actions][parts][attachment]") {
  ui::AppState state = MakeHeadlessState();

  // Upper: 120x40x8 plain plate.
  // Lower: 120x40x8 plate with a 12 mm cutout centred at x=60 along y=[0,20].
  const uint64_t upperId =
      AddPlainPlatePart(state, "UpperPanel", 120.0, 40.0, 8.0);
  const size_t lowerTab = ui::AddPart(state, "LowerPanel");
  ui::SetActivePart(state, lowerTab);
  const uint64_t lowerId = state.parts[lowerTab].id;
  {
    Document& d = *state.document;
    const uint64_t b = AddBox(d, glm::vec3(0.0f), 120.0, 40.0, 8.0);
    const uint64_t c =
        AddBox(d, glm::vec3(54.0f, -1.0f, -1.0f), 12.0, 21.0, 10.0);
    d.AddFeature(
        std::make_unique<BooleanFeature>("Notch", b, c, BooleanOp::Subtract));
    d.Regenerate();
  }

  // Narrow flange plate (18 mm wide in Y, 80 mm long in X, 6 mm thick) for
  // narrow width centering check + its partner.
  const uint64_t narrowAId =
      AddPlainPlatePart(state, "NarrowFlange", 80.0, 18.0, 6.0);
  const uint64_t narrowBId =
      AddPlainPlatePart(state, "NarrowPartner", 80.0, 18.0, 6.0);

  ui::SetActivePart(state, ui::AddAssembly(state, "RowRig"));
  const auto place = [&](uint64_t partId, const char* name, glm::vec3 pos) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = true;
    occ.position = pos;
    return state.assembly->AddOccurrence(occ);
  };

  // 1. Edge row with opening in the middle: missing site is skipped with
  // reason.
  const uint64_t loOcc = place(lowerId, "LowerPanel", glm::vec3(0, 0, 0));
  const uint64_t upOcc = place(upperId, "UpperPanel", glm::vec3(0, 0, 8));
  (void)loOcc;
  {
    const ElementRef edge =
        FindLineEdgeNear(*FindPartDoc(state, upperId), glm::dvec3(0, 0, 8),
                         glm::dvec3(120, 0, 8));
    REQUIRE(edge.IsSet());

    ui::AlongPick along;
    along.occurrence = upOcc;
    along.edge = edge;
    ui::FastenerRequest req;
    req.size = "M6";
    req.nut = "iso4032";

    // Refuses without `holes`, naming the two choices: drilling every part
    // the row crosses is not a default.
    along.pitchMm = 20.0;
    ui::AlongFastenerFit noHoles = ui::FitFastenersAlong(state, along, req);
    CHECK_FALSE(noHoles.ok);
    CHECK_THAT(noHoles.why,
               Catch::Matchers::ContainsSubstring("\"drill\"") &&
                   Catch::Matchers::ContainsSubstring("\"require\""));
    // ...and `fit` with holes "require", where it sizes nothing.
    along.holes = "require";
    along.fit = "close";
    noHoles = ui::FitFastenersAlong(state, along, req);
    CHECK_FALSE(noHoles.ok);
    CHECK_THAT(noHoles.why, Catch::Matchers::ContainsSubstring("`fit`"));
    along.holes = "drill";
    along.fit.clear();
    along.pitchMm.reset();

    // Refuses when neither pitch_mm nor count is given.
    ui::AlongFastenerFit fit = ui::FitFastenersAlong(state, along, req);
    CHECK_FALSE(fit.ok);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "HolePattern") ==
          0);

    // With pitchMm = 20: site at x=50 hits the notch -> skipped with reason.
    along.pitchMm = 20.0;
    fit = ui::FitFastenersAlong(state, along, req);
    INFO(fit.why);
    REQUIRE(fit.ok);
    CHECK(fit.patternId != 0);
    REQUIRE(fit.skipped.size() == 1);
    CHECK_FALSE(fit.skipped.front().reason.empty());
    CHECK_THAT(fit.skipped.front().atMm.x, WithinAbs(60.0, 1e-3));
    // 120 mm at a 20 mm pitch with 12 mm (2d) ends: 20, 40, 60, 80, 100,
    // less the one over the notch -- each 12 mm (2d) in from the edge.
    REQUIRE(fit.fits.size() == 4);
    const double xs[] = {20.0, 40.0, 80.0, 100.0};
    for (size_t i = 0; i < 4; i++) {
      CHECK_THAT(fit.fits[i].plan.front().position.x, WithinAbs(xs[i], 1e-3));
      CHECK_THAT(fit.fits[i].plan.front().position.y, WithinAbs(12.0, 1e-3));
    }
    CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "HolePattern") ==
          1);
    CHECK(CountFeaturesOfType(*FindPartDoc(state, lowerId), "HolePattern") ==
          1);
    CHECK(ui::CheckFasteners(state).findings.empty());
  }

  // 2. Narrow flange face (18 mm < 2 * 12 mm default edge clearance) centres
  // along Y and places `count = 3` screws.
  while (!state.assembly->GetMates().empty())
    state.assembly->RemoveMate(state.assembly->GetMates().back().id);
  while (!state.assembly->GetOccurrences().empty())
    state.assembly->RemoveOccurrence(
        state.assembly->GetOccurrences().back().id);
  place(narrowBId, "NarrowPartner", glm::vec3(0, 0, 0));
  const uint64_t naOcc = place(narrowAId, "NarrowFlange", glm::vec3(0, 0, 6));
  {
    const ElementRef topFace =
        FindFaceNear(*FindPartDoc(state, narrowAId), glm::dvec3(0, 0, 1),
                     glm::dvec3(40, 9, 6));
    REQUIRE(topFace.IsSet());
    ui::AlongPick along;
    along.occurrence = naOcc;
    along.face = topFace;
    along.count = 3;
    along.holes = "drill";
    ui::FastenerRequest req;
    req.size = "M6";
    req.nut = "iso4032";
    const ui::AlongFastenerFit fit = ui::FitFastenersAlong(state, along, req);
    INFO(fit.why);
    REQUIRE(fit.ok);
    REQUIRE(fit.fits.size() == 3);
    for (const auto& f : fit.fits)
      CHECK_THAT(f.plan.front().position.y, WithinAbs(9.0, 1e-3));
    CHECK(ui::CheckFasteners(state).findings.empty());
  }
}

// The line-of-sight overlay is the answer about the model as it was asked:
// an edit to the assembly or to a part in it since takes it away, rather
// than leaving red lines through a post that has moved.
TEST_CASE("The line-of-sight overlay goes when the model it answered changes",
          "[actions][sight]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  const size_t post = ui::AddPart(state, "Post");
  ui::SetActivePart(state, post);
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "PostBody", glm::dvec3(95, -10, -40), 10.0, 20.0, 80.0));
  state.document->Regenerate();
  const uint64_t postId = state.parts[post].id;
  const size_t scene = ui::AddAssembly(state, "Scene");
  ui::SetActivePart(state, scene);
  Occurrence occ;
  occ.partId = postId;
  occ.name = "Post";
  const uint64_t occId = state.assembly->AddOccurrence(occ);

  const nlohmann::json params = {{"from", {{"points_mm", {{200.0, 0.0, 0.0}}}}},
                                 {"to", {{"points_mm", {{-200.0, 0.0, 0.0}}}}},
                                 {"expect", "clear"}};
  const auto drawn = [&] {
    std::vector<PrimVertex> prims;
    ui::AppendSightOverlay(state, prims);
    return prims.size();
  };
  const auto ask = [&] {
    const nlohmann::json ans =
        remote::RunLineOfSightOn(state, *state.assembly, params, true);
    REQUIRE(ans.at("failing").get<size_t>() == 1);
    REQUIRE(drawn() > 0);
  };

  ask();
  // The post moved out of the line: the old answer's lines go.
  state.assembly->FindById(occId)->position = glm::dvec3(0, 500, 0);
  state.assembly->BumpVersion();
  CHECK(drawn() == 0);
  CHECK(state.sightOverlay.blockerChains.empty());

  // The post's part edited: the same.
  state.assembly->FindById(occId)->position = glm::dvec3(0.0);
  state.assembly->BumpVersion();
  ask();
  ui::SetActivePart(state, post);
  state.document->AddFeature(std::make_unique<BoxFeature>(
      "Cap", glm::dvec3(95, -10, 40), 10.0, 20.0, 5.0));
  state.document->Regenerate();
  ui::SetActivePart(state, scene);
  CHECK(drawn() == 0);
}

// A plate with clearance bores at `xs` along y = 12, as its own part slot.
static uint64_t AddBoredRowPlate(ui::AppState& state, const std::string& name,
                                 const std::vector<double>& xs,
                                 double boreDia) {
  const size_t tab = ui::AddPart(state, name);
  ui::SetActivePart(state, tab);
  Document& doc = *state.document;
  uint64_t body = AddBox(doc, glm::vec3(0.0f), 120.0, 40.0, 8.0);
  for (const double x : xs) {
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Bore", glm::vec3(static_cast<float>(x), 12.0f, -1.0f),
        glm::vec3(0, 0, 1), boreDia / 2, 10.0));
    const uint64_t cut = doc.GetFeatures().back()->GetId();
    doc.AddFeature(std::make_unique<BooleanFeature>("Drill", body, cut,
                                                    BooleanOp::Subtract));
    body = doc.GetFeatures().back()->GetId();
  }
  doc.Regenerate();
  return state.parts[tab].id;
}

// A row across a plate and TWO brackets under it: every bracket the row
// crosses is drilled, not only the one under the first site, and the whole
// row is one undo step. A row whose later site is refused changes nothing.
TEST_CASE("fit_fastener along drills every part the row crosses, or nothing",
          "[actions][parts][attachment]") {
  ui::AppState state = MakeHeadlessState();
  const uint64_t upperId = AddPlainPlatePart(state, "Panel", 120.0, 40.0, 8.0);
  const uint64_t aId = AddPlainPlatePart(state, "BracketA", 50.0, 40.0, 8.0);
  const uint64_t bId = AddPlainPlatePart(state, "BracketB", 50.0, 40.0, 8.0);
  // For the refused row: bores at every site but the last in the lower one.
  const uint64_t boredUpId =
      AddBoredRowPlate(state, "BoredUp", {20.0, 40.0, 60.0, 80.0, 100.0}, 6.6);
  const uint64_t boredLoId =
      AddBoredRowPlate(state, "BoredLo", {20.0, 40.0, 60.0, 80.0}, 6.6);

  ui::SetActivePart(state, ui::AddAssembly(state, "Brackets"));
  const auto place = [&](uint64_t partId, const char* name, glm::vec3 pos) {
    Occurrence occ;
    occ.partId = partId;
    occ.name = name;
    occ.fixed = true;
    occ.position = pos;
    return state.assembly->AddOccurrence(occ);
  };
  place(aId, "BracketA", glm::vec3(0, 0, 0));
  place(bId, "BracketB", glm::vec3(70, 0, 0));
  const uint64_t panel = place(upperId, "Panel", glm::vec3(0, 0, 8));

  ui::AlongPick along;
  along.occurrence = panel;
  along.edge = FindLineEdgeNear(*FindPartDoc(state, upperId),
                                glm::dvec3(0, 0, 8), glm::dvec3(120, 0, 8));
  REQUIRE(along.edge.IsSet());
  along.pitchMm = 20.0;
  along.holes = "drill";
  ui::FastenerRequest req;
  req.size = "M6";
  req.nut = "iso4032";
  ui::AlongFastenerFit fit = ui::FitFastenersAlong(state, along, req);
  INFO(fit.why);
  REQUIRE(fit.ok);
  // 20 and 40 over A, 80 and 100 over B; 60 is over the gap.
  REQUIRE(fit.fits.size() == 4);
  CHECK(fit.skipped.size() == 1);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, aId), "Hole") == 1);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, bId), "Hole") == 1);
  CHECK(ui::CheckFasteners(state).findings.empty());
  const size_t placed = state.assembly->GetOccurrences().size();

  // One step: the screws, the pattern and every copy of it.
  ui::GlobalUndo(state);
  CHECK(state.assembly->GetOccurrences().size() == 3);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, upperId), "Hole") == 0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, aId), "Hole") == 0);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, bId), "Hole") == 0);
  ui::GlobalRedo(state);
  CHECK(state.assembly->GetOccurrences().size() == placed);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, bId), "Hole") == 1);
  CHECK(ui::CheckFasteners(state).findings.empty());

  // holes "require" through two bored plates, the lower one without a hole
  // at the last site: the holes there are used as they are, and the site
  // without one is skipped saying so.
  while (!state.assembly->GetMates().empty())
    state.assembly->RemoveMate(state.assembly->GetMates().back().id);
  while (!state.assembly->GetOccurrences().empty())
    state.assembly->RemoveOccurrence(
        state.assembly->GetOccurrences().back().id);
  place(boredLoId, "BoredLo", glm::vec3(0, 0, 0));
  const uint64_t boredUp = place(boredUpId, "BoredUp", glm::vec3(0, 0, 8));
  ui::AlongPick row;
  row.occurrence = boredUp;
  row.edge = FindLineEdgeNear(*FindPartDoc(state, boredUpId),
                              glm::dvec3(0, 0, 8), glm::dvec3(120, 0, 8));
  REQUIRE(row.edge.IsSet());
  row.pitchMm = 20.0;
  row.holes = "require";
  const size_t occsBefore = state.assembly->GetOccurrences().size();
  const size_t undoBefore = state.assemblyHistory.undo.size();
  // A row whose third screw fails to place, after two whole joints are in:
  // refused, and nothing of it stays.
  ui::testing::FailFastenerPlacementAfter(4);
  const ui::AlongFastenerFit refused = ui::FitFastenersAlong(state, row, req);
  INFO(refused.why);
  CHECK_FALSE(refused.ok);
  CHECK(refused.fits.empty());
  CHECK(state.assembly->GetOccurrences().size() == occsBefore);
  CHECK(state.assembly->GetMates().empty());
  CHECK(state.assemblyHistory.undo.size() == undoBefore);

  const ui::AlongFastenerFit required = ui::FitFastenersAlong(state, row, req);
  INFO(required.why);
  REQUIRE(required.ok);
  CHECK(required.fits.size() == 4);
  REQUIRE(required.skipped.size() == 1);
  CHECK_THAT(required.skipped.front().atMm.x, WithinAbs(100.0, 1e-3));
  CHECK(required.skipped.front().reason.find("BoredLo") != std::string::npos);
  CHECK(CountFeaturesOfType(*FindPartDoc(state, boredUpId), "Hole") == 0);
  CHECK(ui::CheckFasteners(state).findings.empty());
  // ...as one step.
  CHECK(state.assemblyHistory.undo.size() == undoBefore + 1);
}

// A sub-assembly that places one part twice: the leaf a stack segment is in
// is named by its whole path, not the root and the part, which name either.
TEST_CASE("fit_fastener through drills the placement it was picked through",
          "[actions][parts][attachment]") {
  ui::AppState state = MakeHeadlessState();
  const uint64_t plateId = AddPlainPlatePart(state, "Plate", 60.0, 60.0, 10.0);
  const uint64_t coverId = AddPlainPlatePart(state, "Cover", 60.0, 60.0, 10.0);
  const size_t pairTab = ui::AddAssembly(state, "Pair");
  ui::SetActivePart(state, pairTab);
  {
    Occurrence first;
    first.partId = plateId;
    first.name = "First";
    first.fixed = true;
    state.assembly->AddOccurrence(first);
    Occurrence second;
    second.partId = plateId;
    second.name = "Second";
    second.fixed = true;
    second.position = glm::vec3(200.0f, 0.0f, 0.0f);
    state.assembly->AddOccurrence(second);
  }
  ui::SetActivePart(state, ui::AddAssembly(state, "Top"));
  Occurrence pair;
  pair.partId = state.parts[pairTab].id;
  pair.refKind = OccurrenceRef::Assembly;
  pair.name = "Pair";
  pair.fixed = true;
  state.assembly->AddOccurrence(pair);
  Occurrence cover;
  cover.partId = coverId;
  cover.name = "Cover";
  cover.fixed = true;
  cover.position = glm::vec3(200.0f, 0.0f, 10.0f);
  const uint64_t coverOcc = state.assembly->AddOccurrence(cover);

  ui::ThroughPick pick;
  pick.occurrence = coverOcc;
  pick.atMm = glm::dvec3(230.0, 30.0, 20.0);
  pick.holes = "drill";
  ui::FastenerRequest req;
  req.size = "M6";
  req.nut = "iso4032";
  const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why << " / " << fit.summary);
  REQUIRE(fit.ok);
  REQUIRE(fit.layers.size() == 2);
  // The plate's hole is at the point picked, in the plate's own frame --
  // (30, 30), not 200 mm off it as read through the first placement.
  const Document& plateDoc = *FindPartDoc(state, plateId);
  REQUIRE(CountFeaturesOfType(plateDoc, "Hole") == 1);
  CHECK(ui::CheckFasteners(state).findings.empty());
  bool boreAtPick = false;
  for (const Body& body : plateDoc.GetBodies())
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const auto edge = Measure::DescribeEdgeAt(body, index);
      if (edge && edge->kind == "circle" &&
          glm::length(glm::dvec2(edge->midpoint) - glm::dvec2(30.0, 30.0)) <
              4.0)
        boreAtPick = true;
    }
  CHECK(boreAtPick);
}

// A bore exactly the screw's diameter is not a clearance hole.
TEST_CASE("fit_fastener through refuses a bore no wider than the screw",
          "[actions][parts]") {
  ui::AppState state = MakeHeadlessState();
  const DrilledPlate exact = MakePlate(state, "Exact", 10.0, 6.0, -1.0, 0.0);
  const uint64_t coverId = AddPlainPlatePart(state, "Cover", 60.0, 60.0, 10.0);
  ui::SetActivePart(state, ui::AddAssembly(state, "Stack"));
  Occurrence lo;
  lo.partId = exact.partId;
  lo.name = "Exact";
  lo.fixed = true;
  state.assembly->AddOccurrence(lo);
  Occurrence up;
  up.partId = coverId;
  up.fixed = true;
  up.position = glm::vec3(-30.0f, -30.0f, 10.0f);
  const uint64_t upOcc = state.assembly->AddOccurrence(up);
  ui::ThroughPick pick;
  pick.occurrence = upOcc;
  pick.atMm = glm::dvec3(0.0, 0.0, 20.0);
  pick.holes = "drill";
  ui::FastenerRequest req;
  req.size = "M6";
  req.nut = "iso4032";
  req.dryRun = true;
  const ui::FastenerFit fit = ui::FitFastenerThrough(state, pick, req);
  INFO(fit.why);
  CHECK_FALSE(fit.ok);
  CHECK(fit.why.find("Exact") != std::string::npos);
  CHECK(fit.why.find("too small") != std::string::npos);
  // ...and `fit` names what holes "require" would drill: nothing.
  pick.holes = "require";
  pick.fit = "close";
  const ui::FastenerFit withFit = ui::FitFastenerThrough(state, pick, req);
  CHECK_FALSE(withFit.ok);
  CHECK(withFit.why.find("`fit`") != std::string::npos);
}
