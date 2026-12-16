// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A run refused on memory is recognised by the guard's record, and a case
// skips on it within its ceiling and fails past it
// (docs/ui/testing.md#a-run-refused-on-memory,
// docs/simulation/README.md#a-memory-refusal).

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "MemoryRefusal.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/fem/Calculix.h" // AvailableMemoryBytes
#include "core/fem/FemMemory.h"
#include "core/fem/FemMeshEstimate.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "remote/RpcErrors.h"
#include "study_fixtures.h"

#include <BRepPrimAPI_MakeBox.hxx>

#include <cmath>
#include <cstdlib>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

using Catch::Matchers::ContainsSubstring;

namespace {

// LOBOLE_AVAILABLE_MEMORY_MB for the scope, as it was after.
class ForcedMemory {
public:
  explicit ForcedMemory(const char* mb) {
    if (const char* was = std::getenv(kName))
      m_was = was;
    ::setenv(kName, mb, 1);
  }
  ~ForcedMemory() {
    if (m_was)
      ::setenv(kName, m_was->c_str(), 1);
    else
      ::unsetenv(kName);
  }

private:
  static constexpr const char* kName = "LOBOLE_AVAILABLE_MEMORY_MB";
  std::optional<std::string> m_was;
};

ElementRef FlatAt(const Document& doc, int axis, double at) {
  const Body& body = doc.GetBodies().at(0);
  for (const auto& [index, name] : body.elementMap.names) {
    const auto f = Measure::DescribeFaceAt(body, index);
    if (f && f->kind == "plane" && std::abs(f->centroid[axis] - at) < 1e-6 &&
        std::abs(std::abs(f->normal[axis]) - 1.0) < 1e-9)
      return ElementRef{body.createdBy, name};
  }
  FAIL("no flat face at " << at);
  return {};
}

// A 60 x 10 x 10 steel cantilever at a 2.5 mm mesh, fixed at one end and
// loaded at the other (the roller case's whole bar); `fixed` false leaves
// it unsupported, which the planner refuses for another reason.
std::string RunBar(bool fixed = true) {
  Document doc;
  auto box =
      std::make_unique<BoxFeature>("Bar", glm::dvec3(0), 60.0, 10.0, 10.0);
  box->SetMaterial("steel");
  doc.AddFeature(std::move(box));
  doc.Regenerate();
  fem::Study s = NewStudy(doc, "Cantilever");
  s.meshSize = 2.5;
  s.converge = fem::ConvergeMode::Never;
  if (fixed) {
    fem::Load f;
    f.id = doc.AllocateId();
    f.type = fem::LoadType::Fixed;
    f.face = FlatAt(doc, 0, 0.0);
    s.loads.push_back(f);
  }
  fem::Load force;
  force.id = doc.AllocateId();
  force.type = fem::LoadType::Force;
  force.face = FlatAt(doc, 0, 60.0);
  force.magnitude = 400.0;
  force.direction = glm::dvec3(0, 0, -1);
  s.loads.push_back(force);
  fem::StudyRuntime rt;
  std::string err;
  if (!fem::RunStudy(doc, s, rt, &err))
    return err.empty() ? std::string("failed") : err;
  return {};
}

// The roller case's ceiling (test_fem_supports.cpp).
constexpr MemoryCeiling kBar{0.25, 20000, 10000};

// The bar run off the case's thread, where the refusal is only recorded
// (the hook skips the case on its own thread alone), for the case to look at.
std::string RunBarAside(bool fixed = true) {
  std::string err;
  std::thread t([&] { err = RunBar(fixed); });
  t.join();
  return err;
}

} // namespace

TEST_CASE("the free memory a test forces is the guards' reading",
          "[fem][memory]") {
  {
    ForcedMemory forced("64");
    CHECK(fem::AvailableMemoryBytes() == 64ull * 1024 * 1024);
  }
  {
    // Not a number of megabytes: said on stderr, and the machine's read.
    ForcedMemory forced("lots");
    CHECK(fem::AvailableMemoryOverrideBytes() == 0);
  }
}

#ifdef HAVE_NETGEN

TEST_CASE("a run refused on memory carries the guard's record",
          "[fem][memory][run]") {
  ForcedMemory forced("1");
  const std::string err = RunBarAside();
  INFO(err);
  REQUIRE_FALSE(err.empty());
  const auto r = fem::MemoryRefusalIn(err);
  REQUIRE(r);
  CHECK(r->machine);
  CHECK(r->availableBytes == 1024 * 1024);
  CHECK(r->needBytes > r->availableBytes / 2);
  CHECK(r->dofs + r->elements > 0);
  CHECK_THAT(err, ContainsSubstring(r->message));

  // The RPC's diagnostic is the same record, under the run's sentence.
  try {
    throw std::runtime_error("study 'Cantilever': " + err);
  } catch (...) {
    const remote::CaughtError caught =
        remote::DescribeCurrentException("run_study");
    REQUIRE(caught.diagnostic.is_object());
    CHECK(caught.diagnostic.at("code") == "insufficient_memory");
    CHECK(caught.diagnostic.at("operation") == "run_study");
    const auto& m = caught.diagnostic.at("memory");
    CHECK(m.at("stage") == r->stage);
    CHECK(m.at("need_bytes") == r->needBytes);
    CHECK(m.at("available_bytes") == r->availableBytes);
  }
}

TEST_CASE("a case skips a memory refusal within its ceiling and fails past it",
          "[fem][memory][run]") {
  ForcedMemory forced("1");
  const std::string err = RunBarAside();
  const auto r = fem::MemoryRefusalIn(err);
  REQUIRE(r);

  const MemoryVerdict within = JudgeMemoryRefusal(*r, kBar);
  CHECK(within.kind == MemoryVerdict::Kind::Skip);
  CHECK_THAT(within.why, ContainsSubstring("refused on memory"));
  CHECK_THAT(within.why, ContainsSubstring(r->message));

  // A model that grew past what the case states it needs: its estimate is
  // held to the ceiling before the skip is decided.
  MemoryCeiling smaller = kBar;
  smaller.gb = 0.5 * static_cast<double>(r->needBytes) / 1e9;
  CHECK(JudgeMemoryRefusal(*r, smaller).kind == MemoryVerdict::Kind::Grew);
  smaller = kBar;
  smaller.elements = r->elements / 2;
  smaller.dofs = r->dofs / 2;
  const MemoryVerdict grew = JudgeMemoryRefusal(*r, smaller);
  CHECK(grew.kind == MemoryVerdict::Kind::Grew);
  CHECK_THAT(grew.why, ContainsSubstring("the model grew"));
  // And a case that states none fails, saying so.
  const MemoryVerdict none = JudgeMemoryRefusal(*r, std::nullopt);
  CHECK(none.kind == MemoryVerdict::Kind::NoCeiling);
  CHECK_THAT(none.why, ContainsSubstring("MEMORY_CEILING"));
}

TEST_CASE("any other failure is not a memory refusal", "[fem][memory][run]") {
  const std::string err = RunBarAside(false); // no support
  INFO(err);
  REQUIRE_FALSE(err.empty());
  CHECK_FALSE(fem::MemoryRefusalIn(err));
}

TEST_CASE("a refusal against a figure the caller gave is the guard under test",
          "[fem][memory]") {
  // On the case's own thread, with no ceiling: the hook leaves it alone.
  fem::MeshSettings settings;
  settings.maxSize = 2.0;
  settings.availableBytes = 1024 * 1024;
  std::string err;
  const auto mesh = fem::MeshWithinMemory(
      BRepPrimAPI_MakeBox(60.0, 10.0, 10.0).Shape(), settings, &err);
  CHECK_FALSE(mesh);
  const auto r = fem::MemoryRefusalIn(err);
  REQUIRE(r);
  CHECK_FALSE(r->machine);
  CHECK(r->stage == "mesh");
}

// Run by ctest under LOBOLE_AVAILABLE_MEMORY_MB=1 (fem_case_grew_on_memory):
// the bar with a ceiling a tenth of its estimate fails where it is refused,
// "the model grew", rather than skipping.
TEST_CASE("a case whose model outgrew its ceiling fails when refused",
          "[.][memory_grew]") {
  MEMORY_CEILING(0.0001, 100, 100);
  RunBar();
  FAIL("the bar was not refused: run with LOBOLE_AVAILABLE_MEMORY_MB=1");
}

#endif // HAVE_NETGEN
