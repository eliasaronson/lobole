// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestPaths.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "TestIO.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/features/FrameFeature.h"
#include "core/fem/FemSolver.h" // OldStudies
#include "core/fem/SimMigration.h"
#include "core/io/Serialization.h"
#include "core/io/SerializeSimulation.h"
#include "remote/RemoteAssembly.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"

#include <glm/gtc/quaternion.hpp>

#include <filesystem>
#include <fstream>

using Catch::Matchers::WithinAbs;
namespace fs = std::filesystem;

namespace {

// A small assembly: three occurrences, two of them of the same part (id 2),
// with distinct transforms, visibility, and a fixed anchor.
AssemblyDocument SampleAssembly() {
  AssemblyDocument asmDoc;

  Occurrence base;
  base.name = "base";
  base.partId = 1;
  base.fixed = true; // grounded anchor
  asmDoc.AddOccurrence(base);

  Occurrence arm;
  arm.name = "arm";
  arm.partId = 2;
  arm.position = glm::vec3(10.0f, 0.0f, 0.0f);
  arm.orientation = glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 0, 1));
  asmDoc.AddOccurrence(arm);

  Occurrence arm2;
  arm2.name = "arm (2)";
  arm2.partId = 2; // same part → the instancing win
  arm2.position = glm::vec3(-5.0f, 3.0f, 1.0f);
  arm2.visible = false;
  arm2.partVersion = "abc123"; // git pin round-trips even before F5 uses it
  asmDoc.AddOccurrence(arm2);

  return asmDoc;
}

void ExpectSameAssembly(const AssemblyDocument& a, const AssemblyDocument& b) {
  REQUIRE(a.OccurrenceCount() == b.OccurrenceCount());
  const auto& oa = a.GetOccurrences();
  const auto& ob = b.GetOccurrences();
  for (size_t i = 0; i < oa.size(); i++) {
    CHECK(oa[i].id == ob[i].id); // order + ids preserved
    CHECK(oa[i].name == ob[i].name);
    CHECK(oa[i].partId == ob[i].partId);
    CHECK(oa[i].partVersion == ob[i].partVersion);
    CHECK(oa[i].visible == ob[i].visible);
    CHECK(oa[i].fixed == ob[i].fixed);
    for (int k = 0; k < 3; k++)
      CHECK_THAT(oa[i].position[k], WithinAbs(ob[i].position[k], 1e-6f));
    for (int k = 0; k < 4; k++)
      CHECK_THAT(oa[i].orientation[k], WithinAbs(ob[i].orientation[k], 1e-6f));
  }
}

} // namespace

TEST_CASE("AssemblyDocument assigns stable ids and finds/removes",
          "[assembly]") {
  AssemblyDocument asmDoc = SampleAssembly();
  REQUIRE(asmDoc.OccurrenceCount() == 3);
  // Ids grow from 1, unique.
  CHECK(asmDoc.GetOccurrences()[0].id == 1);
  CHECK(asmDoc.GetOccurrences()[1].id == 2);
  CHECK(asmDoc.GetOccurrences()[2].id == 3);

  REQUIRE(asmDoc.FindById(2) != nullptr);
  CHECK(asmDoc.FindById(2)->name == "arm");
  CHECK(asmDoc.FindById(999) == nullptr);

  REQUIRE(asmDoc.RemoveOccurrence(2));
  CHECK(asmDoc.OccurrenceCount() == 2);
  CHECK(asmDoc.FindById(2) == nullptr);
  CHECK_FALSE(asmDoc.RemoveOccurrence(2)); // already gone

  // A new add never reuses id 2 (F1 stable-id contract).
  Occurrence extra;
  extra.partId = 3;
  const uint64_t newId = asmDoc.AddOccurrence(extra);
  CHECK(newId == 4);
}

TEST_CASE("Assembly round-trips through the single-file form", "[assembly]") {
  AssemblyDocument original = SampleAssembly();
  const fs::path path =
      fs::temp_directory_path() / "designer_asm_roundtrip.json";
  std::string error;
  REQUIRE(testio::SaveAssembly(original, path.string()));

  // Sanity: the file declares the assembly discriminator + shared version.
  {
    std::ifstream in(path);
    nlohmann::json j = nlohmann::json::parse(in);
    CHECK(j.at("format") == "designer-document");
    CHECK(j.at("kind") == "assembly");
    CHECK(j.at("occurrences").size() == 3);
  }

  auto reloaded = testio::LoadAssembly(path.string());
  REQUIRE(reloaded != nullptr);
  ExpectSameAssembly(original, *reloaded);
  fs::remove(path);
}

TEST_CASE("Assembly round-trips through the directory form", "[assembly]") {
  AssemblyDocument original = SampleAssembly();
  const fs::path dir = fs::temp_directory_path() / "designer_asm_roundtrip.lob";
  fs::remove_all(dir);
  std::string error;
  REQUIRE(testio::SaveAssembly(original, dir.string()));

  // One file per occurrence, named by stable id; index lists the order.
  CHECK(fs::exists(dir / "index.json"));
  CHECK(fs::exists(dir / "occurrences" / "1-base.json"));
  CHECK(fs::exists(dir / "occurrences" / "2-arm.json"));

  auto reloaded = testio::LoadAssembly(dir.string());
  REQUIRE(reloaded != nullptr);
  ExpectSameAssembly(original, *reloaded);
  fs::remove_all(dir);
}

// A FROZEN golden (docs/versioning/format.md): hardcoded keys/values, never
// regenerated. Loading it pins the exact v23 on-disk schema, so a silent key
// rename (which a save→load round-trip would not catch) fails here.
// A FROZEN golden for an assembly's own FEM study (v106, S1): participants
// with roles, a load whose anchor is a CONTACT rather than a face, and a
// pressure that says whose face it is on. An assembly keeps no studies now
// (v226): the reader keeps the file's for the open to move into a
// simulation (fem::SimulationsFromAssembly), which saves them.
TEST_CASE("Frozen v106 assembly golden carries a study", "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v106-assembly-study.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  REQUIRE(asmDoc->OldStudiesRead() != nullptr);
  REQUIRE(asmDoc->OldStudiesRead()->studies.size() == 1);
  const fem::Study& s = asmDoc->OldStudiesRead()->studies[0];
  CHECK(s.id == 3);
  CHECK(s.name == "Upper on lower");
  CHECK(s.meshSize == 12.0);
  REQUIRE(s.participants.size() == 2);
  CHECK(s.participants[0].occurrenceId == 2);
  CHECK(s.participants[0].role == fem::ParticipantRole::Meshed);
  CHECK(s.participants[1].occurrenceId == 1);
  CHECK(s.participants[1].role == fem::ParticipantRole::Rigid);
  CHECK(s.participants[1].meshSize == 20.0);
  REQUIRE(s.loads.size() == 2);
  CHECK(s.loads[0].type == fem::LoadType::Fixed);
  CHECK(s.loads[0].contactWith == 1);
  CHECK(s.loads[0].face.name.empty());
  CHECK(s.loads[1].type == fem::LoadType::Pressure);
  CHECK(s.loads[1].occurrenceId == 2);
  CHECK(s.loads[1].face.name == "1/face5");
  CHECK(s.loads[1].magnitude == 0.5);
  // The loader raised the id counter past the study AND its loads.
  Occurrence extra;
  extra.partId = 9;
  CHECK(asmDoc->AddOccurrence(extra) == 6);
  // Moved, the study is a simulation's, the participants its roles; and it
  // round-trips there, contact anchor included. The assembly saved again
  // keeps none.
  const auto moved =
      fem::SimulationsFromAssembly(*asmDoc->OldStudiesRead(), 1, "Rig");
  REQUIRE(moved.size() == 1);
  const fs::path simPath =
      fs::temp_directory_path() / "designer_asm_study_sim.json";
  REQUIRE(DocumentIO::SaveSimulation(moved[0].sim, simPath.string()));
  auto sim = DocumentIO::LoadSimulation(simPath.string());
  REQUIRE(sim.has_value());
  const fem::Study* back = (*sim)->FindStudy(3);
  REQUIRE(back != nullptr);
  CHECK(back->loads[0].contactWith == 1);
  REQUIRE((*sim)->Roles().size() == 2);
  CHECK((*sim)->Roles()[0].role == fem::ParticipantRole::Meshed);
  fs::remove(simPath);
  const fs::path path = fs::temp_directory_path() / "designer_asm_study.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, path.string()));
  {
    std::ifstream in(path);
    CHECK_FALSE(nlohmann::json::parse(in).contains("studies"));
  }
  auto again = testio::LoadAssembly(path.string());
  REQUIRE(again);
  CHECK(again->OldStudiesRead() == nullptr);
  // The golden's studies in a file of this version were not written by it:
  // refused, naming where studies live (v226).
  {
    nlohmann::json j;
    {
      std::ifstream in(golden);
      j = nlohmann::json::parse(in);
    }
    std::ifstream saved(path);
    j["version"] = nlohmann::json::parse(saved).at("version");
    std::ofstream(path) << j.dump(2);
  }
  auto refused = DocumentIO::LoadAssembly(path.string());
  REQUIRE_FALSE(refused.has_value());
  CHECK_THAT(refused.error(), Catch::Matchers::ContainsSubstring("simulation"));
  fs::remove(path);
}

// v107 (S2): a BONDED participant, and a fixed load on the bonded member's
// own face rather than on a contact.
TEST_CASE("Frozen v107 assembly golden carries a bonded participant",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v107-bonded-study.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  REQUIRE(asmDoc->OldStudiesRead() != nullptr);
  REQUIRE(asmDoc->OldStudiesRead()->studies.size() == 1);
  const fem::Study& s = asmDoc->OldStudiesRead()->studies[0];
  REQUIRE(s.participants.size() == 2);
  CHECK(s.participants[1].role == fem::ParticipantRole::Bonded);
  REQUIRE(s.loads.size() == 2);
  CHECK(s.loads[0].contactWith == 0);
  CHECK(s.loads[0].occurrenceId == 1);
  CHECK(s.loads[0].face.name == "1/face4");
}

// A FROZEN golden for the attachment schema (v72): an occurrence that RIDES
// on another, which is how a fastener travels with the part it is bolted to.
TEST_CASE("Frozen v72 assembly golden carries an attachment",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v72-attachment.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  REQUIRE(asmDoc->GetOccurrences().size() == 2);

  const Occurrence* plate = asmDoc->FindById(1);
  const Occurrence* screw = asmDoc->FindById(2);
  REQUIRE(plate != nullptr);
  REQUIRE(screw != nullptr);
  CHECK(plate->attachedTo == 0); // free, and omitted from the file
  CHECK(screw->attachedTo == 1);
  CHECK_THAT(screw->attachOffset.x, WithinAbs(4.0f, 1e-6f));
  CHECK_THAT(screw->attachOffset.z, WithinAbs(10.0f, 1e-6f));

  // Moving what it rides on carries it, which is the whole point: the
  // placement is DERIVED while the attachment stands.
  asmDoc->FindById(1)->position = glm::vec3(0.0f, 25.0f, 0.0f);
  CHECK(assembly::ApplyAttachments(*asmDoc, nullptr) == 1);
  CHECK_THAT(asmDoc->FindById(2)->position.y, WithinAbs(25.0f, 1e-4f));
  CHECK_THAT(asmDoc->FindById(2)->position.x, WithinAbs(4.0f, 1e-4f));
  // Idempotent: re-running with nothing changed moves nothing.
  CHECK(assembly::ApplyAttachments(*asmDoc, nullptr) == 0);
}

// A FROZEN golden for the seat an attachment follows (v157): the rider names
// its parent's face and the bore whose axis centres it, and its offset is in
// the SEAT's frame
// (docs/parts/README.md#attached-and-mated).
TEST_CASE("Frozen v157 assembly golden carries the seat a rider follows",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v157-attach-seat.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  const Occurrence* screw = asmDoc->FindById(2);
  REQUIRE(screw != nullptr);
  CHECK(screw->attachedTo == 1);
  REQUIRE(screw->attachSeat.IsSet());
  CHECK(screw->attachSeat.face.featureId == 3);
  CHECK(screw->attachSeat.face.name == "1/face5;M3");
  CHECK(screw->attachSeat.axis.name == "2/face0;M3");
  CHECK(screw->attachSeat.innerPath.empty());
  CHECK_THAT(screw->attachOffset.z, WithinAbs(1.6, 1e-12));
  // Written back the way it was read.
  const nlohmann::json j = DocumentIO::OccurrenceToJson(*screw);
  CHECK(j.at("attach_seat").at("face").at("element") == "1/face5;M3");
  CHECK_FALSE(j.at("attach_seat").contains("inner_path"));
  // With no part to resolve its hole in, the rider stays put and SAYS so
  // rather than falling back to the plate's frame.
  int errored = 0;
  CHECK(assembly::ApplyAttachments(*asmDoc, nullptr, nullptr, &errored) == 0);
  CHECK(errored == 1);
  CHECK_FALSE(asmDoc->FindById(2)->attachError.empty());
  CHECK_THAT(asmDoc->FindById(2)->position.z, WithinAbs(11.6, 1e-12));
}

TEST_CASE("Frozen v23 assembly golden loads at the exact schema",
          "[assembly][golden]") {
  // Assembly goldens live in a subdirectory so the part golden harness
  // (which scans tests/golden/ non-recursively for {features,bodies,volumes})
  // does not try to load them as parts.
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v23-assembly.json";
  REQUIRE(fs::exists(golden));
  std::string error;
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->OccurrenceCount() == 3);

  const Occurrence* base = asmDoc->FindById(1);
  REQUIRE(base != nullptr);
  CHECK(base->partId == 1);
  CHECK(base->fixed);
  CHECK_FALSE(base->partVersion.has_value());

  const Occurrence* arm = asmDoc->FindById(2);
  REQUIRE(arm != nullptr);
  CHECK(arm->partId == 2);
  CHECK_THAT(arm->position.x, WithinAbs(10.0f, 1e-6f));
  CHECK_THAT(arm->orientation.z, WithinAbs(0.70710677f, 1e-6f)); // 90° about Z

  const Occurrence* arm2 = asmDoc->FindById(3);
  REQUIRE(arm2 != nullptr);
  CHECK(arm2->partId == 2); // same part as id 2 → the instancing win
  CHECK_FALSE(arm2->visible);
  REQUIRE(arm2->partVersion.has_value());
  CHECK(*arm2->partVersion == "abc123");
}

// v55 froze the occurrence reference KIND. A file written before it has no
// `ref_kind` and means "part" — that default is what keeps every existing
// project loading, so it is pinned here rather than left to the loader's
// value() call.
TEST_CASE("Frozen v55 sub-assembly golden loads at the exact schema",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v55-subassembly.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->OccurrenceCount() == 3);

  const Occurrence* dock = asmDoc->FindById(1);
  REQUIRE(dock != nullptr);
  CHECK(dock->refKind == OccurrenceRef::Assembly);
  CHECK(dock->partId == 7); // a SLOT id, resolved against assemblies

  const Occurrence* gangway = asmDoc->FindById(2);
  REQUIRE(gangway != nullptr);
  CHECK(gangway->refKind == OccurrenceRef::Assembly);
  CHECK_THAT(gangway->position.x, WithinAbs(3000.0f, 1e-6f));

  // No ref_kind at all ⇒ a part, which is what every pre-v55 file means.
  const Occurrence* ladder = asmDoc->FindById(3);
  REQUIRE(ladder != nullptr);
  CHECK(ladder->refKind == OccurrenceRef::Part);
}

// v56 froze the per-occurrence configuration. Two placements of ONE document
// differing only by which configuration they use is the whole point — a
// Gangway "long" beside a Gangway "short" — so the field is pinned per
// occurrence, and its absence (every older file) means "that document's
// active one".
TEST_CASE("Frozen v56 per-occurrence configuration golden",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v56-occurrence-config.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->OccurrenceCount() == 2);
  const Occurrence* lng = asmDoc->FindById(1);
  const Occurrence* shrt = asmDoc->FindById(2);
  REQUIRE(lng != nullptr);
  REQUIRE(shrt != nullptr);
  CHECK(lng->partId == shrt->partId); // ONE document, two placements
  CHECK(lng->configurationId == 0);   // its active configuration
  CHECK(shrt->configurationId == 42); // a named one
}

TEST_CASE("A pre-v56 assembly golden means 'the active configuration'",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v55-subassembly.json";
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  for (const Occurrence& o : asmDoc->GetOccurrences())
    CHECK(o.configurationId == 0);
}

// v57 froze the connector path into a sub-assembly: "the face of the part
// two levels down, in the unit placed here". The chain is ids, not names,
// because it has to survive a rename and be unambiguous when one unit is
// placed twice.
TEST_CASE("Frozen v57 inner-path mate golden", "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v57-inner-mate.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->GetMates().size() == 1);
  const Mate& m = asmDoc->GetMates()[0];
  REQUIRE(m.a.innerPath.size() == 2); // two levels down
  CHECK(m.a.innerPath[0] == 4);
  CHECK(m.a.innerPath[1] == 11);
  CHECK(m.a.anchor.face.name == "2/face3");
  CHECK(m.b.innerPath.empty()); // the ordinary side is untouched
  CHECK(m.b.anchor.origin);
}

// A corner snap (v65) names its point with TWO edges, because a corner has
// no stable name of its own — the ElementMap names faces and edges, not
// vertices. Both halves must survive the round trip or the mate silently
// falls back to one edge's midpoint, which is a different place.
TEST_CASE("Frozen v65 corner-snap mate golden", "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v65-corner-mate.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->GetMates().size() == 1);
  const Mate& m = asmDoc->GetMates()[0];
  CHECK(m.a.anchor.face.name == "1/face3");
  CHECK(m.a.anchor.snapEdge.name == "1/face3;U0");
  CHECK(m.a.anchor.snapEdge2.name == "1/face3;U1");
  CHECK(m.b.anchor.origin);

  // ...and through the CURRENT writer, which is where an unwritten field
  // shows up as a mate that quietly moves on the next save.
  const fs::path tmp = fs::temp_directory_path() / "golden_v65_corner.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, tmp.string()));
  auto reloaded = testio::LoadAssembly(tmp.string());
  REQUIRE(reloaded != nullptr);
  REQUIRE(reloaded->GetMates().size() == 1);
  CHECK(reloaded->GetMates()[0].a.anchor.snapEdge2.name == "1/face3;U1");
  fs::remove(tmp);
}

// Every mate written before v65 has no second edge, and must stay a
// single-edge snap: the field is additive and its absence is the norm.
TEST_CASE("A pre-v65 mate golden has no corner edge", "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v26-assembly.json";
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(!asmDoc->GetMates().empty());
  for (const Mate& m : asmDoc->GetMates()) {
    CHECK_FALSE(m.a.anchor.snapEdge2.IsSet());
    CHECK_FALSE(m.b.anchor.snapEdge2.IsSet());
  }
}

// An older mate has no path and must stay a plain part anchor — the field is
// additive, and its absence is the overwhelmingly common case.
TEST_CASE("A pre-v57 mate golden has no inner path", "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v24-assembly.json";
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(!asmDoc->GetMates().empty());
  for (const Mate& m : asmDoc->GetMates()) {
    CHECK(m.a.innerPath.empty());
    CHECK(m.b.innerPath.empty());
  }
}

// A pre-v55 golden must still read as parts — the compatibility claim above,
// checked against a file that predates the field entirely.
TEST_CASE("A pre-v55 assembly golden reads as part references",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v26-assembly.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  for (const Occurrence& o : asmDoc->GetOccurrences())
    CHECK(o.refKind == OccurrenceRef::Part);
}

// ---- Mates (A3, v24) ------------------------------------------------------

namespace {

// Adds a revolute mate between the two arm occurrences (a face anchor on the
// base, an origin anchor on the arm) to SampleAssembly. Returns the mate id.
uint64_t AddSampleMate(AssemblyDocument& asmDoc) {
  Mate m;
  m.name = "hinge";
  m.type = MateType::Revolute;
  m.a.occurrenceId = 1;
  m.a.anchor.face = ElementRef{4, "4/cap1"};
  m.b.occurrenceId = 2;
  m.b.anchor.origin = true;
  m.flipped = true;
  m.rotation = 0.7853981f;
  m.offset = 2.0f;
  return asmDoc.AddMate(m);
}

void ExpectSameMates(const AssemblyDocument& a, const AssemblyDocument& b) {
  REQUIRE(a.MateCount() == b.MateCount());
  const auto& ma = a.GetMates();
  const auto& mb = b.GetMates();
  for (size_t i = 0; i < ma.size(); i++) {
    CHECK(ma[i].id == mb[i].id);
    CHECK(ma[i].name == mb[i].name);
    CHECK(ma[i].type == mb[i].type);
    CHECK(ma[i].a.occurrenceId == mb[i].a.occurrenceId);
    CHECK(ma[i].a.anchor.origin == mb[i].a.anchor.origin);
    CHECK(ma[i].a.anchor.face.featureId == mb[i].a.anchor.face.featureId);
    CHECK(ma[i].a.anchor.face.name == mb[i].a.anchor.face.name);
    CHECK(ma[i].b.occurrenceId == mb[i].b.occurrenceId);
    CHECK(ma[i].b.anchor.origin == mb[i].b.anchor.origin);
    CHECK(ma[i].type == mb[i].type);
    CHECK(ma[i].flipped == mb[i].flipped);
    CHECK_THAT(ma[i].rotation, WithinAbs(mb[i].rotation, 1e-6f));
    CHECK_THAT(ma[i].offset, WithinAbs(mb[i].offset, 1e-6f));
    CHECK_THAT(ma[i].dx, WithinAbs(mb[i].dx, 1e-6f));
    CHECK_THAT(ma[i].dy, WithinAbs(mb[i].dy, 1e-6f));
    for (int k = 0; k < 4; k++)
      CHECK_THAT(ma[i].ballRotation[k],
                 WithinAbs(mb[i].ballRotation[k], 1e-6f));
  }
}

} // namespace

TEST_CASE("Mates share the occurrence id counter and find/remove",
          "[assembly]") {
  AssemblyDocument asmDoc = SampleAssembly(); // occurrences 1,2,3
  const uint64_t mateId = AddSampleMate(asmDoc);
  CHECK(mateId == 4); // one id space: next after occurrence 3

  // A subsequent occurrence add continues past the mate.
  Occurrence extra;
  extra.partId = 9;
  CHECK(asmDoc.AddOccurrence(extra) == 5);

  REQUIRE(asmDoc.FindMateById(4) != nullptr);
  CHECK(asmDoc.FindMateById(4)->name == "hinge");
  CHECK(asmDoc.FindMateById(2) == nullptr); // that id is an occurrence

  REQUIRE(asmDoc.RemoveMate(4));
  CHECK(asmDoc.MateCount() == 0);
  CHECK_FALSE(asmDoc.RemoveMate(4));
}

TEST_CASE("Assembly with mates round-trips (single-file + directory)",
          "[assembly]") {
  AssemblyDocument original = SampleAssembly();
  AddSampleMate(original);

  SECTION("single file") {
    const fs::path path = fs::temp_directory_path() / "designer_asm_mates.json";
    std::string error;
    REQUIRE(testio::SaveAssembly(original, path.string()));
    {
      std::ifstream in(path);
      nlohmann::json j = nlohmann::json::parse(in);
      CHECK(j.at("mates").size() == 1);
      CHECK(j.at("mates")[0].at("mate_type") == "revolute");
      CHECK(j.at("mates")[0].at("a").at("anchor").at("face").at("element") ==
            "4/cap1");
      CHECK(j.at("mates")[0].at("b").at("anchor").at("origin") == true);
    }
    auto reloaded = testio::LoadAssembly(path.string());
    REQUIRE(reloaded != nullptr);
    ExpectSameAssembly(original, *reloaded);
    ExpectSameMates(original, *reloaded);
    fs::remove(path);
  }

  SECTION("directory") {
    const fs::path dir = fs::temp_directory_path() / "designer_asm_mates.lob";
    fs::remove_all(dir);
    std::string error;
    REQUIRE(testio::SaveAssembly(original, dir.string()));
    CHECK(fs::exists(dir / "mates" / "4-hinge.json"));
    auto reloaded = testio::LoadAssembly(dir.string());
    REQUIRE(reloaded != nullptr);
    ExpectSameAssembly(original, *reloaded);
    ExpectSameMates(original, *reloaded);
    // The id counter is pinned past the mate: a new add is 5, not a reuse.
    CHECK(reloaded->AddOccurrence(Occurrence{}) == 5);
    fs::remove_all(dir);
  }
}

TEST_CASE("A v23 assembly (no mates) still loads under v24", "[assembly]") {
  // Additive bump: the frozen v23 golden must still load, with zero mates.
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v23-assembly.json";
  std::string error;
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  CHECK(asmDoc->OccurrenceCount() == 3);
  CHECK(asmDoc->MateCount() == 0);
}

TEST_CASE("Frozen v24 assembly golden loads at the exact schema",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v24-assembly.json";
  REQUIRE(fs::exists(golden));
  std::string error;
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->OccurrenceCount() == 2);
  REQUIRE(asmDoc->MateCount() == 1);

  const Mate* hinge = asmDoc->FindMateById(3);
  REQUIRE(hinge != nullptr);
  CHECK(hinge->type == MateType::Revolute);
  CHECK(hinge->name == "hinge");
  CHECK(hinge->a.occurrenceId == 1);
  CHECK_FALSE(hinge->a.anchor.origin);
  CHECK(hinge->a.anchor.face.featureId == 4);
  CHECK(hinge->a.anchor.face.name == "4/cap1");
  CHECK(hinge->b.occurrenceId == 2);
  CHECK(hinge->b.anchor.origin);
  CHECK(hinge->flipped);
  CHECK_THAT(hinge->rotation, WithinAbs(0.7853981f, 1e-6f));
}

TEST_CASE("Frozen v25 golden: cylindrical/planar/ball mate schema",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v25-assembly.json";
  REQUIRE(fs::exists(golden));
  std::string error;
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->MateCount() == 2);

  const Mate* planar = asmDoc->FindMateById(3);
  REQUIRE(planar != nullptr);
  CHECK(planar->type == MateType::Planar);
  CHECK_THAT(planar->dx, WithinAbs(3.0f, 1e-6f));
  CHECK_THAT(planar->dy, WithinAbs(4.0f, 1e-6f));
  CHECK_THAT(planar->rotation, WithinAbs(0.5f, 1e-6f));

  const Mate* ball = asmDoc->FindMateById(4);
  REQUIRE(ball != nullptr);
  CHECK(ball->type == MateType::Ball);
  CHECK_THAT(ball->ballRotation.z, WithinAbs(0.3826834f, 1e-6f)); // 45° about Z
  CHECK_THAT(ball->ballRotation.w, WithinAbs(0.9238795f, 1e-6f));

  // Round-trips (write at v25, reload) without losing the new DOF fields.
  const fs::path tmp = fs::temp_directory_path() / "designer_v25_rt.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, tmp.string()));
  auto again = testio::LoadAssembly(tmp.string());
  REQUIRE(again != nullptr);
  CHECK(again->FindMateById(3)->type == MateType::Planar);
  CHECK_THAT(again->FindMateById(3)->dx, WithinAbs(3.0f, 1e-6f));
  CHECK(again->FindMateById(4)->type == MateType::Ball);
  fs::remove(tmp);
}

TEST_CASE("Connector inference snap edge round-trips (v26)", "[assembly]") {
  AssemblyDocument asmDoc = SampleAssembly();
  Mate m;
  m.name = "bolt";
  m.type = MateType::Fastened;
  m.a.occurrenceId = 1;
  m.a.anchor.face = ElementRef{4, "4/cap1"};
  m.a.anchor.snapEdge = ElementRef{4, "4/g7;M1"}; // snapped to a hole center
  m.b.occurrenceId = 2;
  m.b.anchor.origin = true;
  asmDoc.AddMate(m);

  const fs::path path = fs::temp_directory_path() / "designer_snap_rt.json";
  std::string error;
  REQUIRE(testio::SaveAssembly(asmDoc, path.string()));
  {
    std::ifstream in(path);
    nlohmann::json j = nlohmann::json::parse(in);
    const auto& a = j.at("mates")[0].at("a").at("anchor");
    CHECK(a.at("snap_edge").at("element") == "4/g7;M1");
  }
  auto reloaded = testio::LoadAssembly(path.string());
  REQUIRE(reloaded != nullptr);
  const Mate* rm =
      reloaded->GetMates()[0].id ? &reloaded->GetMates()[0] : nullptr;
  REQUIRE(rm != nullptr);
  CHECK(rm->a.anchor.snapEdge.featureId == 4);
  CHECK(rm->a.anchor.snapEdge.name == "4/g7;M1");
  CHECK_FALSE(rm->b.anchor.snapEdge.IsSet()); // origin anchor: no snap
  fs::remove(path);
}

TEST_CASE("Frozen v26 golden: connector snap-edge schema",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v26-assembly.json";
  REQUIRE(fs::exists(golden));
  std::string error;
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc != nullptr);
  REQUIRE(asmDoc->MateCount() == 1);

  const Mate* bolt = asmDoc->FindMateById(3);
  REQUIRE(bolt != nullptr);
  CHECK(bolt->a.anchor.face.name == "4/cap1");
  CHECK(bolt->a.anchor.snapEdge.featureId == 4);
  CHECK(bolt->a.anchor.snapEdge.name == "4/g7;M1");
  CHECK(asmDoc->GetExplodedViews().empty()); // pre-v27: none

  // Round-trips at the current version; a view-less assembly writes NO
  // `exploded` key (the v27 bump is invisible to v26 content).
  const fs::path tmp = fs::temp_directory_path() / "designer_v26_rt.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, tmp.string()));
  {
    std::ifstream in(tmp);
    nlohmann::json j = nlohmann::json::parse(in);
    CHECK_FALSE(j.contains("exploded"));
    CHECK(j.at("mates")[0].at("a").at("anchor").at("snap_edge").at("element") ==
          "4/g7;M1");
  }
  auto again = testio::LoadAssembly(tmp.string());
  REQUIRE(again != nullptr);
  CHECK(again->FindMateById(3)->a.anchor.snapEdge.name == "4/g7;M1");
  fs::remove(tmp);
}

TEST_CASE("Exploded views round-trip (v27, single-file + directory)",
          "[assembly]") {
  AssemblyDocument asmDoc = SampleAssembly();
  ExplodedView view;
  view.name = "service";
  view.steps.push_back({1, glm::vec3(0.0f, 0.0f, 30.0f)});
  view.steps.push_back({2, glm::vec3(-15.0f, 0.0f, 10.0f)});
  const uint64_t viewId = asmDoc.AddExplodedView(view);
  CHECK(viewId >= 3); // shares the occurrence/mate id counter

  std::string error;

  SECTION("single JSON file") {
    const fs::path path =
        fs::temp_directory_path() / "designer_explode_rt.json";
    REQUIRE(testio::SaveAssembly(asmDoc, path.string()));
    auto reloaded = testio::LoadAssembly(path.string());
    REQUIRE(reloaded != nullptr);
    REQUIRE(reloaded->GetExplodedViews().size() == 1);
    const ExplodedView* v = reloaded->FindExplodedViewById(viewId);
    REQUIRE(v != nullptr);
    CHECK(v->name == "service");
    REQUIRE(v->steps.size() == 2);
    CHECK(v->steps[0].occurrenceId == 1);
    CHECK_THAT(v->steps[0].offset.z, WithinAbs(30.0f, 1e-6f));
    CHECK(v->steps[1].occurrenceId == 2);
    CHECK_THAT(v->steps[1].offset.x, WithinAbs(-15.0f, 1e-6f));
    // The id counter is pinned past the view: no reuse after reload.
    CHECK(reloaded->AddOccurrence(Occurrence{}) == viewId + 1);
    fs::remove(path);
  }

  SECTION("directory form: file-per-view under exploded/") {
    const fs::path dir = fs::temp_directory_path() / "designer_explode_rt.lob";
    fs::remove_all(dir);
    REQUIRE(testio::SaveAssembly(asmDoc, dir.string()));
    CHECK(fs::exists(dir / "exploded" /
                     (std::to_string(viewId) + "-service.json")));
    auto reloaded = testio::LoadAssembly(dir.string());
    REQUIRE(reloaded != nullptr);
    REQUIRE(reloaded->GetExplodedViews().size() == 1);
    CHECK(reloaded->FindExplodedViewById(viewId)->steps.size() == 2);

    // Removing the view removes its file on the next save (F3 discipline),
    // and the index drops the `exploded` key entirely.
    REQUIRE(reloaded->RemoveExplodedView(viewId));
    REQUIRE(testio::SaveAssembly(*reloaded, dir.string()));
    CHECK_FALSE(fs::exists(dir / "exploded" /
                           (std::to_string(viewId) + "-service.json")));
    {
      std::ifstream in(dir / "index.json");
      nlohmann::json index = nlohmann::json::parse(in);
      CHECK_FALSE(index.contains("exploded"));
    }
    fs::remove_all(dir);
  }
}

TEST_CASE("A part loader rejects an assembly and vice versa", "[assembly]") {
  AssemblyDocument asmDoc = SampleAssembly();
  const fs::path path = fs::temp_directory_path() / "designer_asm_kind.json";
  REQUIRE(testio::SaveAssembly(asmDoc, path.string()));

  // Loading an assembly as a part must fail cleanly, not throw or misparse.
  const auto asPart = DocumentIO::Load(path.string());
  CHECK_FALSE(asPart.has_value());
  CHECK_FALSE(asPart.error().empty());
  fs::remove(path);
}

// A FROZEN golden for the assembly sequence (v187,
// docs/assemblies/README.md#assembly-sequences): the steps in order, each
// with what it states of its path, round-tripped as written.
TEST_CASE("Frozen v187 assembly golden carries its sequence",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v187-assembly-sequence.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  const AssemblySequence& seq = asmDoc->GetSequence();
  REQUIRE(seq.steps.size() == 3);
  CHECK(seq.allowanceMm == 0.1);
  CHECK(seq.steps[0].occurrences == std::vector<uint64_t>{1});
  CHECK(seq.steps[0].note == "the base");
  CHECK_FALSE(seq.steps[0].direction);
  const SequenceStep& cap = seq.steps[1];
  REQUIRE(cap.direction);
  CHECK(cap.direction->z == -1.0);
  REQUIRE(cap.origin);
  CHECK(cap.origin->z == 5.0);
  CHECK(cap.distanceMm == 20.0);
  const SequenceStep& pin = seq.steps[2];
  CHECK(pin.mateId == 5);
  CHECK(pin.turnDeg == 90.0);
  CHECK(pin.thread);
  CHECK(pin.distanceMm < 0.0); // from clear

  // Saved and loaded again, it is the same sequence.
  const fs::path out = fs::temp_directory_path() / "seq-roundtrip.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, out.string()));
  auto again = testio::LoadAssembly(out.string());
  REQUIRE(again);
  CHECK(DocumentIO::AssemblySequenceToJson(again->GetSequence()) ==
        DocumentIO::AssemblySequenceToJson(seq));
  fs::remove(out);

  // A step key the loader does not know is refused, naming the accepted.
  nlohmann::json bad = DocumentIO::AssemblySequenceToJson(seq);
  bad["steps"][0]["dir"] = {0, 0, 1};
  CHECK_THROWS_WITH(DocumentIO::AssemblySequenceFromJson(bad),
                    Catch::Matchers::ContainsSubstring("accepted"));
}

// The v188 golden: a sequence with a pose step and a group step
// (docs/assemblies/README.md#assembly-sequences), round-tripped as written.
TEST_CASE("Frozen v188 assembly golden carries groups and poses",
          "[assembly][golden]") {
  const fs::path golden = fs::path(TestSourceDir()) / "tests" / "golden" /
                          "assembly" / "v188-assembly-sequence-groups.json";
  REQUIRE(fs::exists(golden));
  auto asmDoc = testio::LoadAssembly(golden.string());
  REQUIRE(asmDoc);
  const AssemblySequence& seq = asmDoc->GetSequence();
  REQUIRE(seq.steps.size() == 3);
  CHECK(seq.steps[0].occurrences == std::vector<uint64_t>{1});
  const SequenceStep& pose = seq.steps[1];
  CHECK(pose.IsPose());
  REQUIRE(pose.pose.size() == 1);
  CHECK(pose.pose[0].mateId == 5);
  CHECK(pose.pose[0].dof == MateDof::Rotation);
  CHECK(pose.pose[0].value == 90.0);
  const SequenceStep& group = seq.steps[2];
  CHECK(group.occurrences == std::vector<uint64_t>{2, 3});
  REQUIRE(group.direction);
  CHECK(group.direction->z == -1.0);

  const fs::path out = fs::temp_directory_path() / "seq-groups-roundtrip.json";
  REQUIRE(testio::SaveAssembly(*asmDoc, out.string()));
  auto again = testio::LoadAssembly(out.string());
  REQUIRE(again);
  CHECK(DocumentIO::AssemblySequenceToJson(again->GetSequence()) ==
        DocumentIO::AssemblySequenceToJson(seq));
  fs::remove(out);

  // A step stating two of occurrence, occurrences and pose is refused.
  nlohmann::json bad = DocumentIO::AssemblySequenceToJson(seq);
  bad["steps"][1]["occurrence"] = 1;
  CHECK_THROWS_WITH(DocumentIO::AssemblySequenceFromJson(bad),
                    Catch::Matchers::ContainsSubstring("one of"));
}

TEST_CASE("set_mate re-anchors connectors in place keeping mate id, single "
          "undo, and honest refusal",
          "[assembly]") {
  using Catch::Matchers::ContainsSubstring;
  using Catch::Matchers::WithinAbs;

  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state, "Base");
  const uint64_t partBase = state.parts.at(0).id;

  state.document->AddFeature(
      std::make_unique<BoxFeature>("Block", glm::dvec3(0.0), 20.0, 20.0, 10.0));
  auto seatA = std::make_unique<FrameFeature>("SeatA");
  seatA->origin[2] = 10.0;
  state.document->AddFeature(std::move(seatA));
  auto seatB = std::make_unique<FrameFeature>("SeatB");
  seatB->origin[0] = 30.0;
  seatB->origin[2] = 10.0;
  state.document->AddFeature(std::move(seatB));
  REQUIRE(state.document->Regenerate());
  const uint64_t boxBaseId = state.document->GetFeature(0)->GetId();
  const uint64_t frameAId = state.document->GetFeature(1)->GetId();
  const uint64_t frameBId = state.document->GetFeature(2)->GetId();
  REQUIRE(!state.document->GetBodies().empty());
  const std::string faceBase =
      state.document->GetBodies()[0].elementMap.names.begin()->second;

  const size_t slotArm = ui::AddPart(state, "Arm");
  const uint64_t partArm = state.parts.at(slotArm).id;
  Document* armDoc = ui::SlotDoc(state, slotArm);
  armDoc->AddFeature(std::make_unique<BoxFeature>("ArmBox", glm::dvec3(0.0),
                                                  10.0, 10.0, 10.0));
  auto armPin = std::make_unique<FrameFeature>("ArmPin");
  armPin->origin[0] = 5.0;
  armPin->origin[1] = 5.0;
  armDoc->AddFeature(std::move(armPin));
  REQUIRE(armDoc->Regenerate());
  const uint64_t armBoxId = armDoc->GetFeature(0)->GetId();
  const uint64_t armPinId = armDoc->GetFeature(1)->GetId();

  const size_t slotFol = ui::AddPart(state, "Follower");
  const uint64_t partFol = state.parts.at(slotFol).id;
  Document* folDoc = ui::SlotDoc(state, slotFol);
  folDoc->AddFeature(
      std::make_unique<BoxFeature>("FolBox", glm::dvec3(0.0), 8.0, 8.0, 8.0));
  REQUIRE(folDoc->Regenerate());

  const size_t asmSlot = ui::AddAssembly(state, "Rig");
  ui::SetActivePart(state, asmSlot);
  AssemblyDocument& asmDoc = *state.assembly;

  Occurrence oBase;
  oBase.name = "Base";
  oBase.partId = partBase;
  oBase.fixed = true;
  const uint64_t occBase = asmDoc.AddOccurrence(oBase);

  Occurrence oArm;
  oArm.name = "Arm";
  oArm.partId = partArm;
  const uint64_t occArm = asmDoc.AddOccurrence(oArm);

  Occurrence oFol;
  oFol.name = "Follower";
  oFol.partId = partFol;
  const uint64_t occFol = asmDoc.AddOccurrence(oFol);

  Mate hinge;
  hinge.name = "Hinge";
  hinge.type = MateType::Revolute;
  hinge.a.occurrenceId = occBase;
  hinge.a.anchor.frameId = frameAId;
  hinge.b.occurrenceId = occArm;
  hinge.b.anchor.origin = true;
  hinge.flipped = false;
  const uint64_t hingeId = asmDoc.AddMate(hinge);

  Mate driven;
  driven.name = "Driven";
  driven.type = MateType::Revolute;
  driven.a.occurrenceId = occBase;
  driven.a.anchor.origin = true;
  driven.b.occurrenceId = occFol;
  driven.b.anchor.origin = true;
  driven.flipped = false;
  const uint64_t drivenId = asmDoc.AddMate(driven);

  Relation rel;
  rel.name = "Gear2x";
  rel.kind = RelationKind::Gear;
  rel.mateA = hingeId;
  rel.mateB = drivenId;
  rel.ratio = ExprValue{2.0};
  asmDoc.AddRelation(rel);

  MotionStudy study;
  study.name = "Sweep";
  study.driverMate = hingeId;
  study.driverDof = MateDof::Rotation;
  study.from = ExprValue{0.0};
  study.to = ExprValue{angles::ToRadians(60.0)};
  study.samples = ExprInt{4};
  study.checkClash = false;
  asmDoc.AddMotionStudy(study);

  Configuration& cfg = asmDoc.AddConfiguration("Turned");
  cfg.mateOverrides.push_back(
      {hingeId, ExprAngle::FromDegrees(45.0), std::nullopt});
  const uint64_t cfgId = cfg.id;

  REQUIRE(ui::SolveActiveAssembly(state) == 0);
  CHECK_THAT(asmDoc.FindById(occArm)->position.x, WithinAbs(0.0, 1e-6));
  CHECK_THAT(asmDoc.FindById(occArm)->position.z, WithinAbs(10.0, 1e-6));

  auto callSetMate = [&](const nlohmann::json& args) {
    const remote::RpcParams rp{args};
    return remote::HandleAssemblyRpc(state, "set_mate", rp);
  };

  const size_t undoBefore = state.assemblyHistory.undo.size();

  // Bad frame name: refused before mutating, naming what Base actually has.
  try {
    (void)callSetMate(
        {{"id", hingeId},
         {"a", {{"occurrence", "Base"}, {"frame", "NoSuchFrame"}}},
         {"name", "ShouldNotStick"}});
    FAIL("expected missing frame refusal");
  } catch (const std::runtime_error& e) {
    const std::string msg = e.what();
    CHECK_THAT(msg, ContainsSubstring("SeatA"));
    CHECK_THAT(msg, ContainsSubstring("SeatB"));
    CHECK_THAT(msg, ContainsSubstring("origin: true"));
    CHECK_THAT(msg,
               ContainsSubstring("feature_id " + std::to_string(boxBaseId)));
  }
  CHECK(state.assemblyHistory.undo.size() == undoBefore);
  CHECK(asmDoc.FindMateById(hingeId)->name == "Hinge");
  CHECK(asmDoc.FindMateById(hingeId)->a.anchor.frameId == frameAId);

  // Bad face element: refused before mutating, naming Arm's connectors/bodies.
  try {
    (void)callSetMate(
        {{"id", hingeId},
         {"b",
          {{"occurrence", "Arm"},
           {"face",
            {{"feature_id", armBoxId}, {"element", "999/no_such_face"}}}}}});
    FAIL("expected missing face refusal");
  } catch (const std::runtime_error& e) {
    const std::string msg = e.what();
    CHECK_THAT(msg, ContainsSubstring("ArmPin"));
    CHECK_THAT(msg,
               ContainsSubstring("feature_id " + std::to_string(armBoxId)));
  }
  CHECK(state.assemblyHistory.undo.size() == undoBefore);
  CHECK(asmDoc.FindMateById(hingeId)->b.anchor.origin);

  // Same-placement pair refused before mutating.
  try {
    (void)callSetMate(
        {{"id", hingeId}, {"b", {{"occurrence", "Base"}, {"origin", true}}}});
    FAIL("expected same-placement refusal");
  } catch (const std::runtime_error& e) {
    CHECK_THAT(std::string(e.what()),
               ContainsSubstring("both sides lie in one placement"));
  }
  CHECK(state.assemblyHistory.undo.size() == undoBefore);

  // Bad snap_edge refused before mutating, naming available bodies/edges.
  try {
    (void)callSetMate(
        {{"id", hingeId},
         {"a",
          {{"occurrence", "Base"},
           {"face", {{"feature_id", boxBaseId}, {"element", faceBase}}},
           {"snap_edge",
            {{"feature_id", boxBaseId}, {"element", "999/no_such_edge"}}}}}});
    FAIL("expected bad snap_edge refusal");
  } catch (const std::runtime_error& e) {
    const std::string msg = e.what();
    CHECK_THAT(msg, ContainsSubstring("snap edge"));
    CHECK_THAT(msg, ContainsSubstring("SeatA"));
    CHECK_THAT(msg, ContainsSubstring("edges:"));
  }
  CHECK(state.assemblyHistory.undo.size() == undoBefore);

  // Single-side re-anchor to a face works too, keeping the mate id.
  {
    const auto ans = callSetMate(
        {{"id", hingeId},
         {"a",
          {{"occurrence", "Base"},
           {"face", {{"feature_id", boxBaseId}, {"element", faceBase}}}}}});
    REQUIRE(ans.has_value());
    CHECK(ans->at("id").get<uint64_t>() == hingeId);
    CHECK(asmDoc.FindMateById(hingeId)->a.anchor.face.name == faceBase);
  }

  // Re-anchor both connectors + edit name and rotation in one undo step,
  // keeping hingeId across the relation, motion study, and configuration.
  const size_t undoBeforeBoth = state.assemblyHistory.undo.size();
  const auto res =
      callSetMate({{"id", hingeId},
                   {"a", {{"occurrence", "Base"}, {"frame", "SeatB"}}},
                   {"b", {{"occurrence", "Arm"}, {"frame", "ArmPin"}}},
                   {"name", "Reanchored"},
                   {"rotation_deg", 30.0}});
  REQUIRE(res.has_value());
  CHECK(state.assemblyHistory.undo.size() == undoBeforeBoth + 1);
  CHECK(res->at("id").get<uint64_t>() == hingeId);
  CHECK(res->at("name").get<std::string>() == "Reanchored");
  CHECK(res->at("a").at("anchor").at("frame").get<uint64_t>() == frameBId);
  CHECK(res->at("b").at("anchor").at("frame").get<uint64_t>() == armPinId);
  CHECK_THAT(res->at("rotation_deg").get<double>(), WithinAbs(30.0, 1e-6));

  // Relation kept driving Follower from Hinge (30 deg * 2 = 60 deg).
  CHECK_THAT(asmDoc.FindMateById(drivenId)->rotation.Degrees(),
             WithinAbs(60.0, 1e-6));
  // Arm moved onto SeatB (30,0,10) with ArmPin (5,5,0) turned 30 deg about Z.
  const double c30 = std::cos(angles::ToRadians(30.0));
  const double s30 = std::sin(angles::ToRadians(30.0));
  CHECK_THAT(asmDoc.FindById(occArm)->position.x,
             WithinAbs(30.0 - (5.0 * c30 - 5.0 * s30), 1e-6));
  CHECK_THAT(asmDoc.FindById(occArm)->position.y,
             WithinAbs(-(5.0 * s30 + 5.0 * c30), 1e-6));
  CHECK_THAT(asmDoc.FindById(occArm)->position.z, WithinAbs(10.0, 1e-6));

  // Configuration holding hingeId still drives it.
  REQUIRE(asmDoc.SetActiveConfiguration(cfgId));
  REQUIRE(ui::SolveActiveAssembly(state) == 0);
  const double c45 = std::cos(angles::ToRadians(45.0));
  const double s45 = std::sin(angles::ToRadians(45.0));
  CHECK_THAT(asmDoc.FindById(occArm)->position.x,
             WithinAbs(30.0 - (5.0 * c45 - 5.0 * s45), 1e-6));
  REQUIRE(asmDoc.SetActiveConfiguration(0));
  REQUIRE(ui::SolveActiveAssembly(state) == 0);

  // Motion study naming hingeId sweeps around SeatB cleanly.
  const motion::Result mres =
      motion::Run(asmDoc, ui::PartResolverFor(state), nullptr,
                  asmDoc.GetMotionStudies()[0]);
  INFO(mres.error);
  REQUIRE(mres.error.empty());
  REQUIRE(mres.samples.size() == 4);
  for (const motion::Sample& s : mres.samples)
    CHECK(s.solved);

  // Single undo reverts both connectors and parameter edits together.
  REQUIRE(ui::UndoAssembly(state));
  const Mate* reverted = asmDoc.FindMateById(hingeId);
  REQUIRE(reverted != nullptr);
  CHECK(reverted->name == "Hinge");
  CHECK(reverted->a.anchor.face.name == faceBase);
  CHECK(reverted->b.anchor.origin);
  CHECK_THAT(reverted->rotation.Degrees(), WithinAbs(0.0, 1e-6));
}
