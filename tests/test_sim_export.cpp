// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// An assembly as a rigid-body model
// (docs/interchange/README.md#exporting-mjcf-and-urdf): the mapping
// (core/io/SimModel.h) on hand-made inputs, the two writers' text, and
// ExportSim on a real assembly. The physics -- the files loaded and run in
// MuJoCo -- is tests/mjcf_export_smoke.py's.

#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Occurrence.h"
#include "core/io/MjcfWriter.h"
#include "core/io/SimModel.h"
#include "core/io/UrdfWriter.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"
#include "ui/FileDialogs.h" // ExportActiveDocument
#include "ui/SimExport.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <glm/gtc/matrix_transform.hpp>

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

sim::UnitIn Unit(uint64_t key, const std::string& name, bool grounded,
                 double kg = 1.0, glm::dvec3 at = glm::dvec3(0.0)) {
  sim::UnitIn u;
  u.key = key;
  u.ref = {key, {}, name};
  u.label = name;
  u.grounded = grounded;
  u.masses.push_back({kg, at, glm::dmat3(1e-4)});
  u.extentM = 0.1;
  return u;
}

// A mate whose two frames stand at `at`, Z along `axis`.
sim::MateIn Mate_(uint64_t key, MateType type, uint64_t a, uint64_t b,
                  glm::dvec3 at = glm::dvec3(0.0),
                  glm::dvec3 axis = {0, 0, 1}) {
  sim::MateIn m;
  m.key = key;
  m.ref = {key, {}, "m" + std::to_string(key)};
  m.type = type;
  m.a = a;
  m.b = b;
  glm::dmat4 f(1.0);
  const glm::dvec3 z = glm::normalize(axis);
  const glm::dvec3 x =
      std::abs(z.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
  const glm::dvec3 y = glm::normalize(glm::cross(z, x));
  f[0] = glm::dvec4(glm::cross(y, z), 0.0);
  f[1] = glm::dvec4(y, 0.0);
  f[2] = glm::dvec4(z, 0.0);
  f[3] = glm::dvec4(at, 1.0);
  m.frameA = m.frameB = f;
  return m;
}

const sim::Body* BodyWith(const sim::Model& m, const std::string& member) {
  for (const sim::Body& b : m.bodies)
    for (const std::string& s : b.members)
      if (s == member)
        return &b;
  return nullptr;
}

bool Lists(const sim::Model& m, const std::string& kind, uint64_t id,
           const std::string& says) {
  for (const sim::NotMapped& n : m.notMapped)
    if (n.kind == kind && n.ref.id == id &&
        n.why.find(says) != std::string::npos)
      return true;
  return false;
}

std::string TempPath(const std::string& name) {
  return (std::filesystem::temp_directory_path() / name).string();
}

std::string Slurp(const std::string& path) {
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

} // namespace

TEST_CASE("fastened and joint mates, riders and grounded occurrences merge",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "frame", true), Unit(2, "bracket", false),
              Unit(3, "arm", false, 2.0, {0.1, 0, 0}),
              Unit(4, "weight", false, 1.0, {0.3, 0, 0}),
              Unit(5, "bolt", false, 0.01)};
  in.mates.push_back(Mate_(10, MateType::Fastened, 1, 2));
  in.mates.push_back(Mate_(11, MateType::Revolute, 2, 3));
  sim::MateIn weld = Mate_(12, MateType::Fastened, 3, 4);
  weld.joint = true;
  in.mates.push_back(weld);
  in.merges.push_back({5, 4}); // a rider on the weight
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  REQUIRE(m->bodies.size() == 2);
  CHECK(BodyWith(*m, "bracket") == &m->bodies[0]); // with the grounded frame
  const sim::Body* arm = BodyWith(*m, "arm");
  REQUIRE(arm != nullptr);
  CHECK(BodyWith(*m, "weight") == arm);
  CHECK(BodyWith(*m, "bolt") == arm);
  REQUIRE(arm->joints.size() == 1);
  CHECK(arm->joints[0].type == sim::Joint::Type::Hinge);
  // Its mass and centre: the three units' together, the frame at the centre.
  CHECK_THAT(arm->mass, WithinAbs(3.01, 1e-12));
  CHECK_THAT(arm->world.x, WithinAbs((0.2 + 0.3) / 3.01, 1e-12));
}

TEST_CASE("the tree takes the slider and closes the loop on a revolute",
          "[interchange][mjcf]") {
  // A slider-crank: ground, crank, rod, piston; the piston slides in the
  // ground.
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "crank", false),
              Unit(3, "rod", false), Unit(4, "piston", false)};
  in.mates = {Mate_(10, MateType::Revolute, 1, 2),
              Mate_(11, MateType::Revolute, 2, 3, {0.03, 0, 0}),
              Mate_(12, MateType::Revolute, 3, 4, {0.1, 0, 0}),
              Mate_(13, MateType::Slider, 1, 4, {0.1, 0, 0}, {1, 0, 0})};
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  const sim::Body* piston = BodyWith(*m, "piston");
  REQUIRE(piston != nullptr);
  REQUIRE(piston->joints.size() == 1);
  CHECK(piston->joints[0].type == sim::Joint::Type::Slide);
  CHECK(piston->joints[0].mate.id == 13);
  // One revolute closes the loop: two connects on its axis.
  REQUIRE(m->loopClosures.size() == 1);
  CHECK(m->connects.size() == 2);
  CHECK(m->JointCount() == 3);
  CHECK(m->EqualityCount() == 2);
  // The slider has no range: written unlimited, and said so.
  CHECK(Lists(*m, "mate", 13, "no range"));
  // Every mated pair is kept from colliding.
  CHECK(m->excludes.size() == 4);
}

TEST_CASE("a loop only a slider closes is refused, naming the mate",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "block", false)};
  in.mates = {Mate_(10, MateType::Slider, 1, 2, {}, {1, 0, 0}),
              Mate_(11, MateType::Slider, 1, 2, {}, {0, 1, 0})};
  const auto m = sim::Build(in, {});
  REQUIRE_FALSE(m);
  CHECK_THAT(m.error(), ContainsSubstring("slider mate 'm11'"));
  CHECK_THAT(m.error(), ContainsSubstring("closes a loop"));
}

TEST_CASE("a moving body of unknown or no mass is refused, and nothing "
          "grounded is refused unless floating",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "arm", false)};
  in.units[1].unknownMass = {"arm"};
  in.mates = {Mate_(10, MateType::Revolute, 1, 2)};
  auto m = sim::Build(in, {});
  REQUIRE_FALSE(m);
  CHECK_THAT(m.error(), ContainsSubstring("mass is unknown"));
  in.units[1].unknownMass.clear();
  in.units[1].masses.clear();
  m = sim::Build(in, {});
  REQUIRE_FALSE(m);
  CHECK_THAT(m.error(), ContainsSubstring("no mass"));

  sim::Input loose;
  loose.units = {Unit(1, "block", false)};
  m = sim::Build(loose, {});
  REQUIRE_FALSE(m);
  CHECK_THAT(m.error(), ContainsSubstring("floating: true"));
  sim::Options floating;
  floating.floating = true;
  m = sim::Build(loose, floating);
  REQUIRE(m);
  REQUIRE(m->bodies[1].joints.size() == 1);
  CHECK(m->bodies[1].joints[0].type == sim::Joint::Type::Free);
}

TEST_CASE("a merged body's inertia is its parts' about their common centre",
          "[interchange][mjcf]") {
  // Two 1 kg points 0.2 m apart on X, each with its own small inertia.
  sim::Input in;
  in.units = {Unit(1, "ground", true),
              Unit(2, "left", false, 1.0, {-0.1, 0, 0}),
              Unit(3, "right", false, 1.0, {0.1, 0, 0})};
  in.mates = {Mate_(10, MateType::Revolute, 1, 2),
              Mate_(11, MateType::Fastened, 2, 3)};
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  const sim::Body& b = m->bodies[1];
  CHECK_THAT(b.mass, WithinAbs(2.0, 1e-12));
  CHECK_THAT(b.world.x, WithinAbs(0.0, 1e-12));
  CHECK_THAT(b.inertia[0][0], WithinAbs(2e-4, 1e-12));
  CHECK_THAT(b.inertia[1][1], WithinAbs(2e-4 + 2 * 0.01, 1e-12));
  CHECK_THAT(b.inertia[2][2], WithinAbs(2e-4 + 2 * 0.01, 1e-12));
}

TEST_CASE("every relation kind lands in an equality or in not_mapped",
          "[interchange][mjcf]") {
  // Three revolutes on the ground: every kind made over them.
  for (int k = 0; k <= static_cast<int>(RelationKind::Table2D); k++) {
    const auto kind = static_cast<RelationKind>(k);
    sim::Input in;
    in.units = {Unit(1, "ground", true), Unit(2, "a", false),
                Unit(3, "b", false), Unit(4, "c", false)};
    in.mates = {Mate_(10, MateType::Revolute, 1, 2),
                Mate_(11, MateType::Revolute, 1, 3),
                Mate_(12, MateType::Revolute, 1, 4)};
    sim::RelationIn r;
    r.ref = {100, {}, "r"};
    r.kind = kind;
    r.mateA = 10;
    r.mateB = 11;
    r.ratio = -0.5;
    r.terms = {{10, MateDof::Rotation, 14},
               {11, MateDof::Rotation, 40},
               {12, MateDof::Rotation, -54}};
    in.relations.push_back(r);
    const auto m = sim::Build(in, {});
    REQUIRE(m);
    const size_t held = m->couplings.size() + m->linearTendons.size();
    const bool listed = Lists(*m, "relation", 100, "");
    INFO("relation kind " << k);
    CHECK(held + (listed ? 1 : 0) == 1);
    if (kind == RelationKind::Gear) {
      REQUIRE(m->couplings.size() == 1);
      CHECK(m->couplings[0].ratio == -0.5);
    }
    if (kind == RelationKind::Sum || kind == RelationKind::Epicyclic)
      CHECK(m->linearTendons.size() == 1);
    if (kind == RelationKind::Table2D || kind == RelationKind::Cam ||
        kind == RelationKind::Contact)
      CHECK(listed);
  }
}

TEST_CASE("a relation's units are SI: mm per radian to m per radian",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "pinion", false),
              Unit(3, "rack", false)};
  in.mates = {Mate_(10, MateType::Revolute, 1, 2),
              Mate_(11, MateType::Slider, 1, 3, {}, {1, 0, 0})};
  sim::RelationIn r;
  r.ref = {100, {}, "rack"};
  r.kind = RelationKind::Rack;
  r.mateA = 10;
  r.mateB = 11;
  r.dofB = MateDof::Offset;
  r.ratio = 12.0; // mm per radian: the pitch radius
  in.relations.push_back(r);
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  REQUIRE(m->couplings.size() == 1);
  CHECK_THAT(m->couplings[0].ratio, WithinAbs(0.012, 1e-15));
}

TEST_CASE("springs: a tendon's rest length takes the preload, a torsion "
          "spring sits on its hinge, a table is left out",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "slider", false, 0.5),
              Unit(3, "arm", false)};
  in.mates = {Mate_(10, MateType::Slider, 1, 2),
              Mate_(11, MateType::Revolute, 1, 3, {0, 0.5, 0}, {0, 1, 0})};
  sim::SpringIn s;
  s.ref = {20, {}, "coil"};
  s.unitA = 1;
  s.unitB = 2;
  s.endA = {0, 0, 0.1};
  s.endB = {0, 0, 0.0};
  s.rateNPerM = 1000.0;
  s.freeLengthM = 0.12;
  s.preloadN = 5.0;
  in.springs.push_back(s);
  sim::SpringIn t;
  t.ref = {21, {}, "torsion"};
  t.kind = SpringKind::Torsion;
  t.mate = 11;
  t.rateNmPerRad = 2.0;
  t.freeAngleRad = 0.1;
  t.preloadNm = 0.2;
  in.springs.push_back(t);
  sim::SpringIn table = s;
  table.ref = {22, {}, "table"};
  table.table = true;
  in.springs.push_back(table);
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  REQUIRE(m->spatialTendons.size() == 1);
  CHECK_THAT(m->spatialTendons[0].springlength, WithinAbs(0.125, 1e-12));
  const sim::Body* arm = BodyWith(*m, "arm");
  REQUIRE(arm->joints.size() == 1);
  CHECK(arm->joints[0].stiffness == 2.0);
  CHECK_THAT(arm->joints[0].springref, WithinAbs(0.2, 1e-12));
  CHECK(Lists(*m, "spring", 22, "table"));
  // The stiffest spring's period over 20 sets the timestep: 0.5 kg on
  // 1000 N/m is 2 pi sqrt(5e-4) = 0.1405 s, its twentieth 7 ms -- over
  // MuJoCo's 2 ms, which stands.
  CHECK(m->timestepFrom == "default");
  sim::Options stated;
  stated.timestepS = 0.001;
  CHECK(sim::Build(in, stated)->timestepFrom == "stated");
}

TEST_CASE("the options are refused by name, decompose among them",
          "[interchange][mjcf]") {
  CHECK(sim::CollisionFromName("hull") == sim::Collision::Hull);
  CHECK(sim::CollisionFromName("none") == sim::Collision::None);
  CHECK_FALSE(sim::CollisionFromName("decompose"));
  CHECK_FALSE(sim::DriversFromName("torque"));
  CHECK(std::string(sim::CollisionList()) == "hull, none");
}

TEST_CASE("the writers: MJCF in radians with each joint at its mate's "
          "value, URDF at mate zero with mimics",
          "[interchange][mjcf]") {
  sim::Input in;
  in.units = {Unit(1, "ground", true), Unit(2, "small", false),
              Unit(3, "large", false)};
  sim::MateIn a = Mate_(10, MateType::Revolute, 1, 2);
  a.rotation = 0.3;
  sim::MateIn b = Mate_(11, MateType::Revolute, 1, 3, {0.06, 0, 0});
  b.rotation = -0.15 + 0.1;
  b.rotationRange = sim::RangeIn{-1.0, 1.0};
  in.mates = {a, b};
  sim::RelationIn r;
  r.ref = {100, {}, "pair"};
  r.kind = RelationKind::Gear;
  r.mateA = 10;
  r.mateB = 11;
  r.ratio = -0.5;
  in.relations.push_back(r);
  sim::DriverIn drive{{200, {}, "turn"}, 10, MateDof::Rotation, 0.0, 1.0};
  in.drivers.push_back(drive);
  const auto m = sim::Build(in, {});
  REQUIRE(m);
  const std::string xml = sim::WriteMjcf(*m, {}, "gears", "gears_meshes");
  CHECK_THAT(xml, ContainsSubstring("angle=\"radian\""));
  CHECK_THAT(xml, ContainsSubstring("ref=\"0.3\""));
  CHECK_THAT(xml, ContainsSubstring("polycoef=\"0 -0.5 0 0 0\""));
  CHECK_THAT(xml, ContainsSubstring("<position name=\"drive_turn\""));
  // The keyframe starts the servo where the joint was exported.
  CHECK_THAT(xml, ContainsSubstring("ctrl=\"0.3\""));
  const sim::UrdfText u = sim::WriteUrdf(*m, {}, "gears", "gears_meshes");
  CHECK_THAT(u.xml, ContainsSubstring("type=\"continuous\""));
  CHECK_THAT(u.xml, ContainsSubstring("type=\"revolute\""));
  // large = -0.5 small + offset, the offset read off the pose exported.
  CHECK_THAT(u.xml, ContainsSubstring("<mimic joint=\"m10_10\" "
                                      "multiplier=\"-0.5\" offset=\"0.1\""));
  bool actuatorListed = false;
  for (const sim::NotMapped& n : u.notHeld)
    actuatorListed |= n.kind == "motion_study" && n.ref.id == 200;
  CHECK(actuatorListed);
}

namespace {

ui::AppState HeadlessState() {
  ui::AppState state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  return state;
}

uint64_t SteelBox(ui::AppState& state, const std::string& name,
                  glm::vec3 size) {
  ui::AddPart(state, name);
  Document& doc = *state.document;
  doc.AddFeature(
      std::make_unique<BoxFeature>(name, glm::vec3(0), size.x, size.y, size.z));
  doc.GetFeature(0)->SetMaterial("steel");
  doc.Regenerate();
  REQUIRE(doc.GetBodies().size() == 1);
  return state.parts[state.activePart].id;
}

Occurrence Place(const std::string& name, uint64_t ref, OccurrenceRef kind,
                 glm::dvec3 at, bool fixed = false) {
  Occurrence o;
  o.name = name;
  o.partId = ref;
  o.refKind = kind;
  o.position = at;
  o.fixed = fixed;
  return o;
}

Mate OriginMate(MateType type, uint64_t a, uint64_t b) {
  Mate m;
  m.type = type;
  m.a.occurrenceId = a;
  m.a.anchor.origin = true;
  m.b.occurrenceId = b;
  m.b.anchor.origin = true;
  m.flipped = false;
  return m;
}

} // namespace

TEST_CASE("an assembly exports: a fastened pair and a rigid sub-assembly "
          "are one body whose inertia is mass_properties' in SI",
          "[interchange][mjcf][assembly]") {
  ui::AppState state = HeadlessState();
  const uint64_t block = SteelBox(state, "Block", {10, 10, 10});
  const uint64_t plate = SteelBox(state, "Plate", {40, 20, 4});
  ui::AddAssembly(state, "Unit");
  const uint64_t unit = state.parts[state.activePart].id;
  state.assembly->AddOccurrence(
      Place("U1", block, OccurrenceRef::Part, {0, 0, 0}));
  state.assembly->AddOccurrence(
      Place("U2", block, OccurrenceRef::Part, {20, 0, 0}));
  ui::AddAssembly(state, "Rig");
  AssemblyDocument& rig = *state.assembly;
  const uint64_t g = rig.AddOccurrence(
      Place("ground", block, OccurrenceRef::Part, {0, 0, -20}, true));
  const uint64_t arm =
      rig.AddOccurrence(Place("arm", plate, OccurrenceRef::Part, {0, 0, 0}));
  const uint64_t u =
      rig.AddOccurrence(Place("unit", unit, OccurrenceRef::Assembly, {}));
  rig.AddMate(OriginMate(MateType::Revolute, g, arm));
  rig.AddMate(OriginMate(MateType::Fastened, arm, u));
  assembly::Solve(rig, ui::PartResolverFor(state),
                  ui::AssemblyResolverFor(state));
  REQUIRE(assembly::SolveErrorsOf(rig).empty());

  const std::string path = TempPath("lobole_sim_rig.xml");
  const auto r = ui::ExportSim(state, ui::SimFormat::Mjcf, {}, path);
  REQUIRE(r);
  CHECK(r->bodies == 1);
  CHECK(r->joints == 1);
  REQUIRE(r->merged.size() == 2);
  CHECK(r->merged[1].second == std::vector<std::string>{"arm", "unit"});
  CHECK(r->meshFiles == 2); // the block once, the plate once

  // The body's mass and inertia: mass_properties' rows for its leaves,
  // combined about their centre, in kg and kg m^2.
  const assembly::AssemblyMass am = assembly::MassProperties(
      rig, ui::PartResolverFor(state), ui::AssemblyResolverFor(state));
  std::vector<assembly::PointInertia> moving;
  for (const assembly::OccurrenceMass& o : am.occurrences)
    if (o.chain.front() != g)
      moving.push_back({o.massG, o.centerOfMass, o.inertiaGmm2});
  REQUIRE(moving.size() == 3);
  double massG = 0.0;
  glm::dvec3 moment(0.0);
  for (const auto& p : moving) {
    massG += p.massG;
    moment += p.massG * p.centre;
  }
  const glm::dmat3 inertia = assembly::InertiaAbout(moving, moment / massG);
  const std::string xml = Slurp(path);
  std::smatch hit;
  REQUIRE(std::regex_search(
      xml, hit,
      std::regex("mass=\"([^\"]+)\" fullinertia=\"([^ ]+) ([^ ]+) ([^ ]+)")));
  CHECK_THAT(std::stod(hit[1]), WithinRel(massG * 1e-3, 1e-6));
  CHECK_THAT(std::stod(hit[2]), WithinRel(inertia[0][0] * 1e-9, 1e-6));
  CHECK_THAT(std::stod(hit[3]), WithinRel(inertia[1][1] * 1e-9, 1e-6));
  CHECK_THAT(std::stod(hit[4]), WithinRel(inertia[2][2] * 1e-9, 1e-6));

  // File > Export: by extension, an assembly only.
  std::string error;
  const std::string urdf = TempPath("lobole_sim_rig.urdf");
  CHECK(ui::ExportActiveDocument(state, urdf, &error));
  CHECK_THAT(Slurp(urdf), ContainsSubstring("<robot name=\"lobole_sim_rig\""));
  CHECK_THAT(state.exportNote, ContainsSubstring("1 joints"));
  ui::SetActivePart(state, 1); // the Block part's tab
  CHECK_FALSE(
      ui::ExportActiveDocument(state, TempPath("lobole_sim_part.xml"), &error));
  CHECK_THAT(error, ContainsSubstring("assembly tab"));
  CHECK_FALSE(std::filesystem::exists(TempPath("lobole_sim_part.xml")));
  for (const std::string& p : {path, urdf})
    std::filesystem::remove(p);
  std::filesystem::remove_all(TempPath("lobole_sim_rig_meshes"));
}
