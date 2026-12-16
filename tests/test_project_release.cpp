// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A closed project is let go (docs/architecture.md#a-closed-project-is-let-go):
// after new_project the process holds none of the old project's shapes, so
// a second build of the same size does not grow the heap. The car stage of
// a generator left an 8 GB instance 1.8 GB for its next stage's study.

#include <catch2/catch_test_macros.hpp>

#include "CostCheck.h"
#include "core/Document.h"
#include "core/Feature.h" // BoxFeature
#include "core/InputHash.h"
#include "core/MeshCollide.h"
#include "ui/AppState.h"
#include "ui/DocumentSlots.h"
#include "ui/ProjectActions.h"

#include <vector>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

namespace {

// What the RPC's new_project does.
void NewProject(ui::AppState& state) {
  ui::ReplaceDocument(state, std::make_unique<Document>());
  state.parts.clear();
  ui::EnsureParts(state, "Part 1");
  ui::MarkProjectOpened(state, "");
}

// A part of `n` boxes, each weighed, meshed for collision, hashed (as an
// assembly's input hash does) and measured against its neighbour: the
// shared memos (the volume cache, the collision meshes, the digest memo)
// each take every body.
void Build(ui::AppState& state, int n) {
  Document& doc = *state.document;
  for (int i = 0; i < n; i++)
    doc.AddFeature(std::make_unique<BoxFeature>(
        "Box " + std::to_string(i), glm::vec3(12.0f * i, 0, 0), 10, 10, 10));
  REQUIRE(doc.Regenerate());
  const std::vector<Body>& bodies = doc.GetBodies();
  REQUIRE(bodies.size() == static_cast<size_t>(n));
  for (size_t i = 0; i < bodies.size(); i++) {
    CHECK(bodies[i].shape.Volume() > 999.0);
    collide::Warm(bodies[i].shape);
    CHECK(inputhash::DigestOf(bodies[i].shape) != 0);
    if (i > 0)
      CHECK(collide::Nearest(bodies[i - 1].shape, glm::dmat4(1.0),
                             bodies[i].shape, glm::dmat4(1.0), 2.0)
                .known);
  }
}

double HeapInUseMb() {
#if defined(__GLIBC__)
  const struct mallinfo2 mi = mallinfo2();
  return static_cast<double>(mi.uordblks + mi.hblkhd) / 1048576.0;
#else
  return 0.0;
#endif
}

} // namespace

TEST_CASE("A new project lets go of the one before", "[io][project]") {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);

  constexpr int kBoxes = 300;
  Build(state, kBoxes);
  REQUIRE(collide::CacheSize() >= static_cast<size_t>(kBoxes));
  NewProject(state);
  // No collision mesh of the old project's is kept, and no digest.
  CHECK(collide::CacheSize() == 0);
  CHECK(inputhash::HeldShapeDigests().empty());

#if defined(__GLIBC__)
  // A second and a third build of the same project: the heap after each
  // closes is where it was after the one before (allowing for what a first
  // use of anything leaves behind), not one project bigger each time.
  const double closed1 = HeapInUseMb();
  Build(state, kBoxes);
  const double open2 = HeapInUseMb();
  NewProject(state);
  const double closed2 = HeapInUseMb();
  Build(state, kBoxes);
  NewProject(state);
  const double closed3 = HeapInUseMb();
  const double project = open2 - closed1;
  INFO("one project " << project << " MB; closed " << closed1 << ", " << closed2
                      << ", " << closed3 << " MB");
  // glibc's counters: a sanitizer's allocator replaces malloc and leaves
  // them at zero, so a sanitized build checks the release above, not this.
  CHECK_COST(project > 1.0);
  // Measured: 0.005 MB with the memos let go, 8 MB (a box's collision mesh
  // and its solid, 300 times over) without.
  CHECK_COST(closed3 - closed2 < 0.02 * project);
#endif
}
