// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a motion job's worker reads, and what it shares with the tab
// (docs/assemblies/README.md#background-motion-copies-share-no-shape).
//
// The worker runs while the frame goes on with the live documents: it
// meshes them for the screen, an export meshes them at its own tolerance,
// an edit cuts their bodies. OpenCASCADE writes onto the shape for every one
// of those (a triangulation on each face, polygons and p-curves on each
// edge), and a Document::CopyWithGeometry hands its copy the SAME shapes.
// The first case below is that hazard, shown without threads: what the
// frame writes onto the tab's shape is on the copy's. The second is the
// copies a motion job takes now, which share no TShape with the tab.

#include <catch2/catch_test_macros.hpp>

#include "cad/CADKernel.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "ui/AppState.h"
#include "ui/BackgroundJobs.h"
#include "ui/DocumentSlots.h"
#include "ui/MotionActions.h"
#include "ui/ProjectActions.h"

#include <BRep_TEdge.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <memory>
#include <set>
#include <string>

namespace {

// Every face, edge and vertex TShape of `s`, and its own.
std::set<const void*> SubShapes(const CADShape& s) {
  std::set<const void*> out{s.GeometryId()};
  for (const TopAbs_ShapeEnum kind : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX})
    for (TopExp_Explorer x(s.GetShape(), kind); x.More(); x.Next())
      out.insert(x.Current().TShape().get());
  return out;
}

bool ShareAny(const CADShape& a, const CADShape& b) {
  const std::set<const void*> sa = SubShapes(a), sb = SubShapes(b);
  for (const void* t : sa)
    if (sb.count(t) != 0)
      return true;
  return false;
}

// How many curve representations the edges of `s` carry: a boolean adds
// p-curves, a mesher polygons on the triangulation.
size_t EdgeCurves(const CADShape& s) {
  size_t n = 0;
  for (TopExp_Explorer x(s.GetShape(), TopAbs_EDGE); x.More(); x.Next()) {
    const auto te = Handle(BRep_TEdge)::DownCast(x.Current().TShape());
    n += static_cast<size_t>(te->Curves().Size());
  }
  return n;
}

// A block standing on the pin's top face (z = 20), the pin's top edge on
// its bottom face.
CADShape Block() {
  return CADKernel::Instance().CreateBox(glm::dvec3(-10.0, -10.0, 20.0),
                                         glm::dvec3(10.0, 10.0, 30.0));
}

std::unique_ptr<Document> Pin() {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0.0), glm::dvec3(0, 0, 1), 6.0, 20.0));
  REQUIRE(doc->GetBodies().size() == 1);
  return doc;
}

} // namespace

TEST_CASE("A geometry-reusing copy holds its source's shapes, and what the "
          "kernel writes onto them",
          "[motion][copy][document]") {
  const std::unique_ptr<Document> live = Pin();
  const std::unique_ptr<Document> copy = Document::CopyWithGeometry(*live);
  const CADShape& mine = copy->GetBodies()[0].shape;
  const CADShape& theirs = live->GetBodies()[0].shape;
  // The same TShape: the copy is the source's bodies handed over.
  REQUIRE(mine.GeometryId() == theirs.GeometryId());

  // An export meshes the tab's body at its own tolerance, in place
  // (CADKernel::SaveSTL): the copy's shape is meshed with it.
  const size_t before = EdgeCurves(mine);
  (void)theirs.GenerateMesh(0.01);
  CHECK(EdgeCurves(mine) > before);
  CHECK(mine.GenerateMesh().indices.size() ==
        theirs.GenerateMesh(0.01).indices.size());

  // A boolean takes the tab's body (a cut by it, as CADShape::Difference
  // builds a feature's): the p-curves it computes for the pin's top edge,
  // which lies on the block's face, are written onto an edge the copy reads.
  const size_t meshed = EdgeCurves(mine);
  REQUIRE(Block().Difference(theirs).IsValid());
  CHECK(EdgeCurves(mine) > meshed);
}

TEST_CASE("A motion job's copies share no shape with the tab, and the next "
          "job reads the same ones",
          "[motion][copy][mate_range]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Pin");
  state.document->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0.0), glm::dvec3(0, 0, 1), 6.0, 20.0));
  const uint64_t partId = state.parts[0].id;
  const Document& live = *state.document;
  const CADShape& theirs = live.GetBodies()[0].shape;

  std::string error;
  std::shared_ptr<const void> held;
  const std::unique_ptr<Document> first =
      ui::MotionWorkerCopy(state, live, &error, &held);
  INFO(error);
  REQUIRE(first != nullptr);
  REQUIRE(held != nullptr); // read from the kept copies
  const CADShape& mine = first->GetBodies()[0].shape;
  // Nothing in common, down to the vertices; the same solid.
  CHECK_FALSE(ShareAny(mine, theirs));
  CHECK(mine.Volume() == theirs.Volume());
  CHECK(first->LastRegenStats().executed == 0);

  // What the frame writes onto the tab's shape stays there.
  const size_t meshedCopy = mine.GenerateMesh().indices.size();
  const size_t curves = EdgeCurves(mine);
  (void)theirs.GenerateMesh(0.01);
  REQUIRE(Block().Difference(theirs).IsValid());
  REQUIRE(EdgeCurves(theirs) > curves);
  CHECK(EdgeCurves(mine) == curves);
  CHECK(mine.GenerateMesh().indices.size() == meshedCopy);

  // While a run holds them its worker may be reading them, and preparing a
  // run meshes its copies on the frame: the next copy is its own.
  std::shared_ptr<const void> second;
  const std::unique_ptr<Document> busy =
      ui::MotionWorkerCopy(state, live, &error, &second);
  REQUIRE(busy != nullptr);
  CHECK(second == nullptr);
  CHECK_FALSE(ShareAny(busy->GetBodies()[0].shape, mine));
  CHECK_FALSE(ShareAny(busy->GetBodies()[0].shape, theirs));

  // Let go, the next job reads the same copies: what is remembered by shape
  // (exact contacts, face frames, collision meshes) answers it too.
  held.reset();
  const std::unique_ptr<Document> again =
      ui::MotionWorkerCopy(state, live, &error, &second);
  REQUIRE(again != nullptr);
  CHECK(second != nullptr);
  CHECK(again->GetBodies()[0].shape.GeometryId() == mine.GeometryId());
  second.reset();

  // A real job holds them from its start until it is reaped.
  const size_t asmSlot = ui::AddAssembly(state, "Hinge");
  ui::SetActivePart(state, asmSlot);
  Occurrence a;
  a.name = "Base";
  a.partId = partId;
  a.fixed = true;
  const uint64_t oa = state.assembly->AddOccurrence(a);
  Occurrence b;
  b.name = "Arm";
  b.partId = partId;
  b.position = glm::dvec3(30.0, 0.0, 0.0);
  const uint64_t ob = state.assembly->AddOccurrence(b);
  Mate m;
  m.type = MateType::Revolute;
  m.name = "hinge";
  m.a.occurrenceId = oa;
  m.a.anchor.origin = true;
  m.b.occurrenceId = ob;
  m.b.anchor.origin = true;
  const uint64_t hinge = state.assembly->AddMate(m);
  REQUIRE(ui::StartMateRange(state, motion::RangeAsk{hinge}, nullptr, &error));
  INFO(error);
  CHECK(ui::MotionWorkerCopy(state, live, &error, &second) != nullptr);
  CHECK(second == nullptr);
  ui::JoinBackgroundJobs(state, "mate_range");
  CHECK(ui::MotionWorkerCopy(state, live, &error, &second) != nullptr);
  CHECK(second != nullptr);
  second.reset();

  // A closed project's shapes are not kept for it.
  ui::MarkProjectOpened(state, "");
  CHECK(state.motionShapeCopies == nullptr);
}

TEST_CASE("A motion job's copy carries the part's opposite hand, the same "
          "shapes on every job until an edit",
          "[motion][copy][mate_range]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Pin");
  state.document->AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0.0, 8.0, 0.0), glm::dvec3(0, 0, 1), 6.0, 20.0));
  const Document& live = *state.document;
  // The frame (or the run's own flatten) builds the live part's hand.
  const CADShape theirs = live.Mirrored().GetBodies()[0].shape;

  std::string error;
  std::shared_ptr<const void> held;
  std::unique_ptr<Document> first =
      ui::MotionWorkerCopy(state, live, &error, &held);
  INFO(error);
  REQUIRE(first != nullptr);
  REQUIRE(held != nullptr);
  const CADShape mine = first->Mirrored().GetBodies()[0].shape;
  CHECK_FALSE(ShareAny(mine, theirs));
  CHECK_FALSE(ShareAny(mine, live.GetBodies()[0].shape));
  CHECK(mine.Volume() == theirs.Volume());
  // The mirror image (across XZ), not the part: the pin stood at y = +8.
  glm::dvec3 lo, hi;
  mine.GetBoundingBox(lo, hi);
  CHECK(hi.y < 0.0);
  held.reset();

  // The next job's copy hands out the same shapes, not a new reflection:
  // what is meshed and remembered by shape answers it too.
  first.reset();
  const std::unique_ptr<Document> again =
      ui::MotionWorkerCopy(state, live, &error, &held);
  REQUIRE(again != nullptr);
  CHECK(again->Mirrored().GetBodies()[0].shape.GeometryId() ==
        mine.GeometryId());
  held.reset();

  // An edit makes it another hand.
  state.document->AddFeature(std::make_unique<CylinderFeature>(
      "Head", glm::dvec3(0.0, 8.0, 20.0), glm::dvec3(0, 0, 1), 10.0, 4.0));
  (void)live.Mirrored();
  const std::unique_ptr<Document> edited =
      ui::MotionWorkerCopy(state, live, &error, &held);
  REQUIRE(edited != nullptr);
  const CADShape after = edited->Mirrored().GetBodies()[0].shape;
  CHECK(after.GeometryId() != mine.GeometryId());
  CHECK(edited->Mirrored().GetBodies().size() == 2);
}
