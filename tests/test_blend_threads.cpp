// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A fillet regenerates to the same body whatever else is building at the
// time (docs/modeling/README.md#one-blend-at-a-time). OpenCASCADE's blend
// builder keeps scratch state in function-local statics, shared by every
// thread, and a project open regenerates its parts side by side: the same
// file came up with 142 faces in one session and 152 in another.

#include <catch2/catch_test_macros.hpp>

#include "TestPaths.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/HeavyBuild.h"
#include "core/io/Serialization.h"

#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <latch>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace {

// A thin airfoil section (a spline and its 3 mm blunt trailing edge),
// extruded, its two trailing-edge corners rounded R1.2: the part whose
// round failed in some sessions and built in others.
nlohmann::json Fixture() {
  std::ifstream in(fs::path(TestSourceDir()) /
                   "tests/fixtures/blend_trailing_edge.json");
  REQUIRE(in);
  return nlohmann::json::parse(in);
}

// A fresh document of the part up to the round: the section and its
// extrusion.
std::unique_ptr<Document> UpToRound(const nlohmann::json& fixture) {
  auto doc = std::make_unique<Document>();
  const nlohmann::json& features = fixture.at("features");
  for (size_t i = 0; i + 1 < features.size(); i++)
    doc->AddFeature(DocumentIO::FeatureFromJson(features[i]));
  return doc;
}

// The round, at `radius`, added to `doc` (its regeneration), and what it made,
// in a form two runs compare by: the round's error, or the body's faces, edges
// and volume (to 1e-3 mm^3).
std::string Round(Document& doc, const nlohmann::json& fixture, double radius) {
  nlohmann::json spec = fixture.at("features").back();
  spec["radius"] = radius;
  doc.AddFeature(DocumentIO::FeatureFromJson(spec));
  const Feature* round = doc.GetFeature(doc.GetFeatures().size() - 1);
  if (!round->GetError().empty())
    return "error: " + round->GetError();
  if (doc.GetBodies().size() != 1)
    return "bodies: " + std::to_string(doc.GetBodies().size());
  const CADShape& shape = doc.GetBodies()[0].shape;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape.GetShape(), TopAbs_EDGE, edges);
  char buf[96];
  std::snprintf(buf, sizeof buf, "faces %d edges %d volume %.3f",
                shape.FaceCount(), edges.Extent(),
                std::round(shape.Volume() * 1e3) / 1e3);
  return buf;
}

} // namespace

TEST_CASE("A fillet builds the same body while others build beside it",
          "[fillet][threads]") {
  const nlohmann::json fixture = Fixture();
  // Every round of its own size, the fixture's R1.2 first: rounds that
  // compute the same thing write the same numbers to the shared state, so
  // only different ones overwrite each other's -- and a build of a chain
  // already built is a lookup (heavy::Find), not a build.
  constexpr int kThreads = 6, kEach = 8;
  std::vector<double> radius(kThreads * kEach);
  for (size_t i = 0; i < radius.size(); i++)
    radius[i] = 1.2 - 0.008 * static_cast<double>(i);
  std::vector<std::string> alone;
  for (const double r : radius) {
    alone.push_back(Round(*UpToRound(fixture), fixture, r));
    INFO("R" << r << " built alone: " << alone.back());
    REQUIRE(alone.back().rfind("faces", 0) == 0);
  }
  heavy::ForgetAll(); // built again below, not looked up

  // The threads regenerate their rounds on fresh documents of the part,
  // released together so the builds overlap: what a project open does with
  // its parts. Before the blend builder was taken one at a time, every run
  // of this saw rounds that failed, and bodies of another volume, among
  // them.
  std::vector<std::unique_ptr<Document>> docs;
  for (size_t i = 0; i < radius.size(); i++)
    docs.push_back(UpToRound(fixture));
  std::vector<std::string> beside(radius.size());
  std::latch start(kThreads);
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; t++)
    threads.emplace_back([&, t] {
      start.arrive_and_wait();
      for (int k = 0; k < kEach; k++) {
        const size_t i = static_cast<size_t>(t * kEach + k);
        beside[i] = Round(*docs[i], fixture, radius[i]);
      }
    });
  for (std::thread& t : threads)
    t.join();
  int differ = 0;
  for (size_t i = 0; i < radius.size(); i++) {
    if (beside[i] == alone[i])
      continue;
    differ++;
    UNSCOPED_INFO("R" << radius[i] << " alone: " << alone[i]
                      << "\n      side by side: " << beside[i]);
  }
  CHECK(differ == 0);
}
