// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Two memos a generator's car fills cold on its first ask, now filled on
// every core before the walk that reads them
// (docs/performance/README.md#generator-rpcs): a BOM's mass integrals and an
// assembly key's shape digests. The walk reads the memo, so what it answers
// must be what the walk alone, one body after another, would have taken.

#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/InputHash.h"
#include "core/MassProps.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

// An assembly "Rig" placing parts of round and flat faces (the round ones
// are the integrator's suspect faces, each estimated twice), built afresh:
// two projects made by it hold equal geometry in different shapes.
struct Rig {
  ui::AppState state;
  std::vector<uint64_t> parts;
  Rig() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    const size_t rig = ui::AddAssembly(state, "Rig");
    for (int i = 0; i < 6; i++) {
      const size_t tab = ui::AddPart(state, "Part " + std::to_string(i));
      ui::SetActivePart(state, tab);
      Document& d = *state.document;
      const double s = 10.0 + 7.0 * i;
      std::vector<std::unique_ptr<Feature>> fs;
      fs.push_back(std::make_unique<BoxFeature>(
          "Block", glm::dvec3(3.0 * i, -1.0, 2.0), s, 0.6 * s, 0.4 * s));
      fs.push_back(std::make_unique<SphereFeature>(
          "Ball", glm::dvec3(40.0 + i, 5.0, -3.0), 4.0 + i));
      fs.push_back(std::make_unique<CylinderFeature>(
          "Pin", glm::dvec3(-20.0, 2.0 * i, 0.0),
          glm::normalize(glm::dvec3(1.0, 0.3 * i, 0.7)), 2.5 + 0.5 * i,
          30.0 + i));
      for (auto& f : fs) {
        f->SetMaterial("steel");
        d.AddFeature(std::move(f));
      }
      REQUIRE(d.Regenerate());
      parts.push_back(state.parts[tab].id);
      ui::SetActivePart(state, rig);
      Occurrence o;
      o.partId = parts.back();
      o.name = "Part " + std::to_string(i);
      o.position = glm::dvec3(100.0 * i, 0.0, 0.0);
      state.assembly->AddOccurrence(o);
      ui::SetActivePart(state, tab);
    }
    ui::SetActivePart(state, rig);
  }
};

bool SameBits(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

} // namespace

TEST_CASE("A BOM's masses, integrated on every core, are the ones taken one "
          "at a time",
          "[bom][mass]") {
  Rig cold;
  // each part weighed on its own, one body after another, nothing warmed
  std::map<uint64_t, Measure::DocumentMass> alone;
  for (const uint64_t id : cold.parts) {
    const auto m =
        Measure::MassOfBodies(ui::PartDocById(cold.state, id)->GetBodies());
    REQUIRE(m);
    alone[id] = *m;
  }
  Rig warmed; // equal geometry, other shapes: its integrals not yet taken
  const ui::BomTable bom = ui::ComputeBom(warmed.state);
  REQUIRE(bom.rows.size() == warmed.parts.size());
  for (size_t i = 0; i < warmed.parts.size(); i++) {
    const ui::BomRow* row = nullptr;
    for (const ui::BomRow& r : bom.rows)
      if (r.partId == warmed.parts[i])
        row = &r;
    REQUIRE(row != nullptr);
    const Measure::DocumentMass& want = alone.at(cold.parts[i]);
    CHECK(SameBits(row->unitVolume, want.volume));
    REQUIRE(row->massKnown);
    CHECK(SameBits(row->unitMassG, want.massG));
  }
  // and the bodies, figure by figure
  for (size_t i = 0; i < warmed.parts.size(); i++) {
    const auto got = Measure::MassOfBodies(
        ui::PartDocById(warmed.state, warmed.parts[i])->GetBodies());
    const Measure::DocumentMass& want = alone.at(cold.parts[i]);
    REQUIRE(got->bodies.size() == want.bodies.size());
    for (size_t b = 0; b < want.bodies.size(); b++) {
      CHECK(SameBits(got->bodies[b].surfaceArea, want.bodies[b].surfaceArea));
      for (int k = 0; k < 3; k++) {
        CHECK(SameBits(got->bodies[b].centerOfMass[k],
                       want.bodies[b].centerOfMass[k]));
        for (int l = 0; l < 3; l++)
          CHECK(SameBits(got->bodies[b].inertia[k][l],
                         want.bodies[b].inertia[k][l]));
      }
    }
  }
}

TEST_CASE("An assembly's key, its digests taken on every core, is the one "
          "walked one at a time",
          "[motion]") {
  const auto key = [](Rig& r) {
    return motion::AssemblyInputKey(*r.state.assembly,
                                    ui::PartResolverFor(r.state),
                                    ui::AssemblyResolverFor(r.state));
  };
  // one thread: the warm-up is the walk's own order, one shape at a time
  Rig serial;
  const char* was = std::getenv("LOBOLE_SWEEP_THREADS");
  const std::string keep = was ? was : "";
  setenv("LOBOLE_SWEEP_THREADS", "1", 1);
  const uint64_t one = key(serial);
  if (was)
    setenv("LOBOLE_SWEEP_THREADS", keep.c_str(), 1);
  else
    unsetenv("LOBOLE_SWEEP_THREADS");
  Rig parallel;
  CHECK(key(parallel) == one);
  // what the memo now holds is each shape's digest
  for (const uint64_t id : parallel.parts)
    for (const Body& b : ui::PartDocById(parallel.state, id)->GetBodies()) {
      inputhash::Hasher memo, plain;
      memo.Shape(b.shape);
      plain.U64(inputhash::ShapeDigestOf(b.shape.GetShape()));
      CHECK(memo.Digest() == plain.Digest());
    }
}
