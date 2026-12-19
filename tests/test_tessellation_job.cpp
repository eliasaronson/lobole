// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// What a tessellation job's workers read
// (docs/assemblies/README.md#opening-a-big-assembly). The workers run while
// the frame goes on with the documents, and the frame meshes and cuts their
// shapes, which writes onto every face and edge it touches. A worker's copy
// of a shape READS those faces and edges, so it is taken on the frame when
// the job starts, and the workers never hold the document's shape.

#include <catch2/catch_test_macros.hpp>

#include "cad/CADKernel.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"

#include <TopExp_Explorer.hxx>

#include <memory>
#include <set>
#include <utility>
#include <vector>

namespace {

std::set<const void*> SubShapes(const CADShape& s) {
  std::set<const void*> out{s.GeometryId()};
  for (const TopAbs_ShapeEnum kind : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX})
    for (TopExp_Explorer x(s.GetShape(), kind); x.More(); x.Next())
      out.insert(x.Current().TShape().get());
  return out;
}

} // namespace

TEST_CASE("A tessellation job's workers read copies taken on the frame, not "
          "the document's shapes",
          "[tessellation][copy][assembly]") {
  ui::AppState state;
  Document doc;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Pin", glm::dvec3(0.0), glm::dvec3(0, 0, 1), 6.0, 20.0));
  REQUIRE(doc.GetBodies().size() == 1);
  const CADShape& theirs = doc.GetBodies()[0].shape;
  const std::set<const void*> live = SubShapes(theirs);

  // The same part under two keys (two materials): one shape, one copy.
  ui::PartRenderKey steel{1, 0, "steel"}, brass{1, 0, "brass"};
  std::shared_ptr<ui::TessellationJob> job =
      ui::StartTessellationJob(state, {{steel, &doc}, {brass, &doc}});
  REQUIRE(job != nullptr);
  const std::vector<const void*>& reads = ui::TessellationJobReads(*job);
  REQUIRE(reads.size() == 1);
  CHECK(live.count(reads[0]) == 0);

  REQUIRE(ui::WaitTessellationJob(*job));
  const std::vector<ui::FinishedPart> done = ui::TakeFinishedParts(*job);
  REQUIRE(done.size() == 2);
  for (const ui::FinishedPart& part : done) {
    REQUIRE(part.bodies.size() == 1);
    CHECK_FALSE(part.bodies[0].vertices.empty());
  }
  CHECK(ui::TessellationJobSpent(*job));
}
