// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Springs at a display pose
// (docs/assemblies/README.md#springs-at-a-display-pose): a spring whose ends
// a pose moves apart is drawn stretched between them -- its part scaled
// along its axis from the length it is built at -- in the assembly in front
// and inside a flexible sub-assembly the pose reaches into, while the
// document, the spring and its part stay as they were.

#include "core/Document.h"
#include "core/Occurrence.h"
#include "core/Spring.h"
#include "core/features/FrameFeature.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DisplayPose.h"
#include "ui/DocumentSlots.h"
#include "ui/FlexibleActions.h"
#include "ui/SpringActions.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <string>

namespace {

void AddWay(Document& d) {
  auto f = std::make_unique<FrameFeature>("way", FrameKind::Explicit);
  f->zAxis = glm::dvec3(1, 0, 0);
  f->xAxis = glm::dvec3(0, 0, 1);
  d.AddFeature(std::move(f));
  d.Regenerate();
}

// A rail fixed at the origin and a carriage on it (a slider along X), a
// return spring from the rail at x = -60 to the carriage's origin: 60 mm
// long where the slide stands at 0. Built in the assembly in front.
struct Slide {
  uint64_t rail = 0, carriage = 0, slide = 0, spring = 0;

  Slide(ui::AppState& state, uint64_t railPart, uint64_t carriagePart) {
    AssemblyDocument& a = *state.assembly;
    Occurrence r;
    r.name = "Rail";
    r.partId = railPart;
    r.fixed = true;
    rail = a.AddOccurrence(r);
    Occurrence c;
    c.name = "Carriage";
    c.partId = carriagePart;
    carriage = a.AddOccurrence(c);
    Mate m;
    m.name = "slide";
    m.type = MateType::Slider;
    m.a.occurrenceId = rail;
    m.a.anchor.frameId =
        ui::PartDocById(state, railPart)->GetFeature(0)->GetId();
    m.b.occurrenceId = carriage;
    m.b.anchor.frameId =
        ui::PartDocById(state, carriagePart)->GetFeature(0)->GetId();
    m.offsetRange = MateRange{-50.0, 50.0};
    slide = a.AddMate(m);
    ui::SolveActiveAssembly(state);
    Spring s;
    s.name = "Return";
    s.a.at.occurrenceId = rail;
    s.a.pointMm = glm::dvec3(-60, 0, 0);
    s.b.at.occurrenceId = carriage;
    s.b.pointMm = glm::dvec3(0, 0, 0);
    s.freeLengthMm = 80.0;
    s.rateNPerMm = 2.0;
    s.wireDMm = 3.0;
    s.coilDMm = 20.0;
    s.coils = 10.0; // solid at 30 mm
    std::string why;
    spring = ui::AddSpring(state, s, &why);
    INFO(why);
    REQUIRE(spring != 0);
  }
};

struct Parts {
  ui::AppState state;
  uint64_t rail = 0, carriage = 0;
  Parts() {
    state.document = std::make_unique<Document>();
    state.commands = std::make_unique<CommandStack>();
    ui::EnsureParts(state);
    state.parts.at(0).name = "Rail";
    AddWay(*state.document);
    rail = state.parts.at(0).id;
    ui::AddPart(state, "Carriage");
    AddWay(*state.document);
    carriage = state.parts.at(1).id;
  }
};

ui::DisplayPoseOutcome SlideTo(ui::AppState& state, std::vector<uint64_t> path,
                               uint64_t mate, double mm) {
  ui::DisplayPoseRequest req;
  req.mates.push_back({std::move(path), mate, MateDof::Offset, mm});
  return ui::SetDisplayPose(state, req);
}

// The axis a drawn matrix stretches: its Z column, as a vector.
glm::dvec3 ZOf(const glm::dmat4& m) { return glm::dvec3(m[2]); }
glm::dvec3 OriginOf(const glm::dmat4& m) { return glm::dvec3(m[3]); }

} // namespace

TEST_CASE("A display pose draws a spring stretched between its moved ends",
          "[spring][display_pose]") {
  Parts p;
  ui::AddAssembly(p.state, "Slide");
  Slide s(p.state, p.rail, p.carriage);
  AssemblyDocument& a = *p.state.assembly;
  const Spring& spring = *a.FindSpringById(s.spring);
  const Document* part = ui::PartDocById(p.state, spring.partId);
  REQUIRE(part != nullptr);
  CHECK(ui::SpringPartLength(*part, spring) == Catch::Approx(60.0));
  const uint64_t version = a.Version(), stamp = part->SaveStamp();
  const glm::dmat4 placed = a.FindById(spring.occurrenceId)->Rigid();

  // Out 20 mm: 80 mm between the ends, the coil drawn 80/60 as long.
  const ui::DisplayPoseOutcome out = SlideTo(p.state, {}, s.slide, 20.0);
  REQUIRE(out.springs.size() == 1);
  const auto& row = out.springs[0];
  CHECK(row.id == s.spring);
  CHECK(row.drawn == "stretched");
  CHECK(row.lengthMm == Catch::Approx(80.0));
  CHECK(row.builtLengthMm == Catch::Approx(60.0));
  CHECK(row.error.empty());
  glm::dmat4 drawn;
  REQUIRE(ui::DisplayPoseTop(p.state, spring.occurrenceId, drawn));
  CHECK(glm::length(OriginOf(drawn) - glm::dvec3(-60, 0, 0)) < 1e-9);
  // Z along the axis, as long as the stretch: its built end lands on b.
  const glm::dvec3 end(drawn * glm::dvec4(0, 0, 60.0, 1.0));
  CHECK(glm::length(end - glm::dvec3(20, 0, 0)) < 1e-9);
  CHECK(glm::length(ZOf(drawn)) == Catch::Approx(80.0 / 60.0));
  CHECK(ui::DisplayMatrixOf(p.state, *a.FindById(spring.occurrenceId)) ==
        drawn);

  // In 35 mm: 25 mm, under solid -- drawn there, and said.
  const ui::DisplayPoseOutcome in = SlideTo(p.state, {}, s.slide, -35.0);
  REQUIRE(in.springs.size() == 1);
  CHECK(in.springs[0].lengthMm == Catch::Approx(25.0));
  CHECK(in.springs[0].error.find("solid") != std::string::npos);

  // Nothing written: the document, the spring's part and its placement.
  CHECK(a.Version() == version);
  CHECK(part->SaveStamp() == stamp);
  CHECK(ui::SpringPartLength(*part, spring) == Catch::Approx(60.0));
  CHECK(a.FindById(spring.occurrenceId)->Rigid() == placed);
  ui::ClearDisplayPose(p.state);
  CHECK(ui::DisplayMatrixOf(p.state, *a.FindById(spring.occurrenceId)) ==
        placed);

  // The pose of the document itself draws it as it is: no row.
  CHECK(SlideTo(p.state, {}, s.slide, 0.0).springs.empty());
}

TEST_CASE("A display pose stretches a spring inside a flexible "
          "sub-assembly it poses",
          "[spring][display_pose]") {
  Parts p;
  const uint64_t slideSlot =
      p.state.parts.at(ui::AddAssembly(p.state, "Slide")).id;
  Slide s(p.state, p.rail, p.carriage);
  const uint64_t springOcc =
      p.state.assembly->FindSpringById(s.spring)->occurrenceId;
  ui::AddAssembly(p.state, "Machine");
  Occurrence u;
  u.name = "slide unit";
  u.partId = slideSlot;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  u.position = {0, 200, 50};
  const uint64_t unit = p.state.assembly->AddOccurrence(u);
  ui::SolveActiveAssembly(p.state);
  std::string why;
  REQUIRE(ui::SetOccurrenceFlexible(p.state, unit, true, &why));

  const ui::DisplayPoseOutcome out = SlideTo(p.state, {unit}, s.slide, 30.0);
  INFO(why);
  REQUIRE(out.springs.size() == 1);
  CHECK(out.springs[0].path == std::vector<uint64_t>{unit});
  CHECK(out.springs[0].lengthMm == Catch::Approx(90.0));
  glm::dmat4 drawn;
  REQUIRE(ui::DisplayPoseLeaf(p.state, unit, {springOcc}, drawn));
  // In the machine's frame: the unit stands at (0, 200, 50).
  CHECK(glm::length(OriginOf(drawn) - glm::dvec3(-60, 200, 50)) < 1e-9);
  const glm::dvec3 end(drawn * glm::dvec4(0, 0, 60.0, 1.0));
  CHECK(glm::length(end - glm::dvec3(30, 200, 50)) < 1e-9);
}

// A pose asking an assembly exactly what the pose shown asked of it takes
// that solve (docs/assemblies/README.md#a-pose-that-repeats-a-solve): a
// film's sub-frames move the machine and keep its values, and cost no solve.
TEST_CASE("A display pose that repeats an assembly's values reuses its solve",
          "[display_pose]") {
  Parts p;
  const uint64_t slideSlot =
      p.state.parts.at(ui::AddAssembly(p.state, "Slide")).id;
  Slide s(p.state, p.rail, p.carriage);
  const uint64_t springOcc =
      p.state.assembly->FindSpringById(s.spring)->occurrenceId;
  const uint64_t machineSlot =
      p.state.parts.at(ui::AddAssembly(p.state, "Machine")).id;
  Occurrence u;
  u.name = "slide unit";
  u.partId = slideSlot;
  u.refKind = OccurrenceRef::Assembly;
  u.fixed = true;
  const uint64_t unit = p.state.assembly->AddOccurrence(u);
  ui::SolveActiveAssembly(p.state);
  std::string why;
  REQUIRE(ui::SetOccurrenceFlexible(p.state, unit, true, &why));
  ui::AddAssembly(p.state, "Stage");
  Occurrence m;
  m.name = "machine";
  m.partId = machineSlot;
  m.refKind = OccurrenceRef::Assembly;
  const uint64_t machine = p.state.assembly->AddOccurrence(m);
  ui::SolveActiveAssembly(p.state);

  const auto pose = [&](double mm, glm::dvec3 at) {
    ui::DisplayPoseRequest req;
    req.mates.push_back({{machine, unit}, s.slide, MateDof::Offset, mm});
    req.places.push_back({{machine}, at, std::nullopt});
    return ui::SetDisplayPose(p.state, req);
  };
  const auto springEnd = [&] {
    glm::dmat4 drawn;
    REQUIRE(ui::DisplayPoseLeaf(p.state, machine, {unit, springOcc}, drawn));
    return glm::dvec3(drawn * glm::dvec4(0, 0, 60.0, 1.0));
  };
  const ui::DisplayPoseOutcome first = pose(30.0, {0, 0, 0});
  REQUIRE(first.solved.size() == 1);
  CHECK_FALSE(first.solved[0].reused);
  CHECK(glm::length(springEnd() - glm::dvec3(30, 0, 0)) < 1e-9);
  // The same value, the machine moved: the solve taken, drawn moved.
  const ui::DisplayPoseOutcome moved = pose(30.0, {500, 0, 0});
  REQUIRE(moved.solved.size() == 1);
  CHECK(moved.solved[0].reused);
  CHECK(moved.solved[0].path == first.solved[0].path);
  CHECK(glm::length(springEnd() - glm::dvec3(530, 0, 0)) < 1e-9);
  // Another value: solved again.
  const ui::DisplayPoseOutcome other = pose(10.0, {500, 0, 0});
  REQUIRE(other.solved.size() == 1);
  CHECK_FALSE(other.solved[0].reused);
  CHECK(glm::length(springEnd() - glm::dvec3(510, 0, 0)) < 1e-9);
  // Cleared, nothing to take: the same value solves again.
  ui::ClearDisplayPose(p.state);
  CHECK_FALSE(pose(10.0, {500, 0, 0}).solved[0].reused);
}
