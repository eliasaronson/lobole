// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Mirrored occurrences (docs/assemblies/README.md#mirrored-occurrences): a
// part placed as its opposite hand. Every check here is of the OUTCOME
// through the real pipeline -- Flatten, the solver, the attachments, the
// mass and the clash measures -- on a bracket with nothing symmetric about
// it, against the mirror image computed by hand.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/Handedness.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/Occurrence.h"
#include "core/io/Serialization.h"

#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Vertex.hxx>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <vector>

using Catch::Matchers::WithinAbs;

namespace {

const assembly::AssemblyResolver kNoAssemblies = [](uint64_t) {
  return static_cast<const AssemblyDocument*>(nullptr);
};

// An L-bracket nothing reflects onto itself: a 10 x 20 x 5 plate from the
// origin into +y, and an 2 x 3 x 8 upright standing off its corner. Steel,
// so it weighs.
std::unique_ptr<Document> BuildBracket() {
  auto doc = std::make_unique<Document>();
  auto plate = std::make_unique<BoxFeature>("Plate", glm::dvec3(0, 0, 0), 10.0,
                                            20.0, 5.0);
  plate->SetMaterial("steel");
  doc->AddFeature(std::move(plate));
  auto post =
      std::make_unique<BoxFeature>("Post", glm::dvec3(3, 7, 5), 2.0, 3.0, 8.0);
  post->SetMaterial("steel");
  doc->AddFeature(std::move(post));
  doc->Regenerate();
  return doc;
}

// A plate with a "bore": a cylinder standing in it, a body of its own, so a
// rider has a planar seat face and an axis face to sit on.
std::unique_ptr<Document> BuildSeatPlate() {
  auto doc = std::make_unique<Document>();
  doc->AddFeature(std::make_unique<BoxFeature>("Plate", glm::dvec3(0, 0, 0),
                                               40.0, 30.0, 5.0));
  doc->AddFeature(std::make_unique<CylinderFeature>(
      "Bore", glm::dvec3(10, 7, 0), glm::dvec3(0, 0, 1), 2.0, 5.0));
  doc->Regenerate();
  return doc;
}

std::vector<glm::dvec3> Vertices(const std::vector<Body>& bodies,
                                 const glm::dmat4& xf) {
  std::vector<glm::dvec3> out;
  for (const Body& b : bodies) {
    const Body placed = PlacedBody(b, xf);
    for (TopExp_Explorer ex(placed.shape.GetShape(), TopAbs_VERTEX); ex.More();
         ex.Next()) {
      const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(ex.Current()));
      out.push_back({p.X(), p.Y(), p.Z()});
    }
  }
  return out;
}

// Every point of `a` has a point of `b` within `tol`, and the other way.
bool SamePoints(const std::vector<glm::dvec3>& a,
                const std::vector<glm::dvec3>& b, double tol = 1e-6) {
  const auto covered = [tol](const std::vector<glm::dvec3>& from,
                             const std::vector<glm::dvec3>& in) {
    for (const glm::dvec3& p : from)
      if (std::none_of(in.begin(), in.end(), [&](const glm::dvec3& q) {
            return glm::length(p - q) < tol;
          }))
        return false;
    return true;
  };
  return !a.empty() && covered(a, b) && covered(b, a);
}

glm::dvec3 FlipY(glm::dvec3 p) { return {p.x, -p.y, p.z}; }

std::vector<glm::dvec3> FlipY(std::vector<glm::dvec3> ps) {
  for (glm::dvec3& p : ps)
    p = FlipY(p);
  return ps;
}

const assembly::FlatInstance*
LeafOf(const std::vector<assembly::FlatInstance>& flat, uint64_t occ) {
  for (const assembly::FlatInstance& f : flat)
    if (f.occurrenceId == occ)
      return &f;
  return nullptr;
}

} // namespace

TEST_CASE("A mirrored occurrence is its part's mirror image, placed rigidly",
          "[assembly][mirror]") {
  auto bracket = BuildBracket();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return bracket.get();
  };
  AssemblyDocument asmDoc;
  Occurrence left;
  left.partId = 1;
  left.position = {5, 40, 2};
  left.orientation = glm::angleAxis(0.3, glm::normalize(glm::dvec3(1, 2, 3)));
  const uint64_t lid = asmDoc.AddOccurrence(left);
  Occurrence right = left;
  right.mirror = true;
  const uint64_t rid = asmDoc.AddOccurrence(right);

  const auto flat = assembly::Flatten(asmDoc, resolve, kNoAssemblies);
  REQUIRE(flat);
  const assembly::FlatInstance* l = LeafOf(*flat, lid);
  const assembly::FlatInstance* r = LeafOf(*flat, rid);
  REQUIRE(l != nullptr);
  REQUIRE(r != nullptr);
  CHECK_FALSE(l->mirrored);
  CHECK(r->mirrored);
  // The matrix is the rigid placement on both: the reflection is in the
  // bodies, never in a world matrix.
  CHECK(hand::IsProper(r->world));
  CHECK(r->world == l->world);
  CHECK(r->part != l->part);

  // Every vertex of the mirrored placement is the source's part reflected
  // about its own XZ plane, then placed.
  std::vector<glm::dvec3> expect;
  for (const glm::dvec3& p : Vertices(bracket->GetBodies(), glm::dmat4(1.0)))
    expect.push_back(glm::dvec3(l->world * glm::dvec4(FlipY(p), 1.0)));
  CHECK(SamePoints(Vertices(r->part->GetBodies(), r->world), expect));
  // ...and it is a solid, not inside out: the same positive volume.
  for (size_t i = 0; i < bracket->GetBodies().size(); i++)
    CHECK_THAT(r->part->GetBodies()[i].shape.Volume(),
               WithinAbs(bracket->GetBodies()[i].shape.Volume(), 1e-6));
  // Every face keeps its name.
  for (size_t i = 0; i < bracket->GetBodies().size(); i++)
    CHECK(r->part->GetBodies()[i].elementMap.names ==
          bracket->GetBodies()[i].elementMap.names);
}

TEST_CASE("A mirrored occurrence weighs the same, its centre and inertia "
          "reflected",
          "[assembly][mirror]") {
  auto bracket = BuildBracket();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return bracket.get();
  };
  AssemblyDocument asLeft, asRight;
  Occurrence o;
  o.partId = 1;
  asLeft.AddOccurrence(o);
  o.mirror = true;
  asRight.AddOccurrence(o);
  const assembly::AssemblyMass ml = assembly::MassProperties(asLeft, resolve);
  const assembly::AssemblyMass mr = assembly::MassProperties(asRight, resolve);
  REQUIRE(ml.massKnown);
  REQUIRE(mr.massKnown);
  CHECK_THAT(mr.massG, WithinAbs(ml.massG, 1e-9));
  CHECK_THAT(mr.volume, WithinAbs(ml.volume, 1e-6));
  const glm::dvec3 c = FlipY(ml.centerOfMass);
  CHECK_THAT(mr.centerOfMass.x, WithinAbs(c.x, 1e-6));
  CHECK_THAT(mr.centerOfMass.y, WithinAbs(c.y, 1e-6));
  CHECK_THAT(mr.centerOfMass.z, WithinAbs(c.z, 1e-6));
  // S I S: the products of inertia with y change sign, the rest stay.
  for (int i = 0; i < 3; i++)
    for (int k = 0; k < 3; k++) {
      const double sign = (i == 1) != (k == 1) ? -1.0 : 1.0;
      CHECK_THAT(mr.inertiaGmm2[i][k],
                 WithinAbs(sign * ml.inertiaGmm2[i][k],
                           1e-6 * std::abs(ml.inertiaGmm2[0][0])));
    }
}

TEST_CASE("A revolute on a mirrored part reads opposite in sense",
          "[assembly][mirror]") {
  // The car's two sides: a left rail and the right rail (the left placed
  // mirrored), and an arm hung on each by a revolute about its origin. The
  // right arm is the left arm placed mirrored. Driven -10 degrees, the right
  // arm stands exactly where the mirror image (y -> -y) of the left at +10
  // stands: the opposite hand turns the opposite way.
  auto rail = BuildBracket();
  auto arm = BuildBracket();
  const assembly::PartResolver resolve = [&](uint64_t id, uint64_t) {
    return id == 1 ? rail.get() : arm.get();
  };
  AssemblyDocument asmDoc;
  Occurrence o;
  o.partId = 1;
  o.fixed = true;
  const uint64_t railL = asmDoc.AddOccurrence(o);
  o.mirror = true;
  const uint64_t railR = asmDoc.AddOccurrence(o);
  o = {};
  o.partId = 2;
  o.position = {50, 50, 50};
  const uint64_t armL = asmDoc.AddOccurrence(o);
  o.mirror = true;
  const uint64_t armR = asmDoc.AddOccurrence(o);
  const auto hinge = [&](uint64_t base, uint64_t moving, double deg) {
    Mate m;
    m.type = MateType::Revolute;
    m.a.occurrenceId = base;
    m.a.anchor.origin = true;
    m.b.occurrenceId = moving;
    m.b.anchor.origin = true;
    m.flipped = false;
    m.rotation = glm::radians(deg);
    return asmDoc.AddMate(m);
  };
  hinge(railL, armL, 10.0);
  const uint64_t right = hinge(railR, armR, -10.0);
  REQUIRE(assembly::Solve(asmDoc, resolve).erroredMates == 0);

  const auto flat = assembly::Flatten(asmDoc, resolve, kNoAssemblies);
  REQUIRE(flat);
  const assembly::FlatInstance* l = LeafOf(*flat, armL);
  const assembly::FlatInstance* r = LeafOf(*flat, armR);
  REQUIRE(l != nullptr);
  REQUIRE(r != nullptr);
  CHECK(hand::IsProper(r->world));
  const auto leftAt = Vertices(l->part->GetBodies(), l->world);
  CHECK(SamePoints(Vertices(r->part->GetBodies(), r->world), FlipY(leftAt)));

  // At +10 on both sides it is NOT the mirror image: the sense is the
  // physics of an opposite hand, not a relabelling.
  asmDoc.FindMateById(right)->rotation = glm::radians(10.0);
  REQUIRE(assembly::Solve(asmDoc, resolve).erroredMates == 0);
  const auto flat2 = assembly::Flatten(asmDoc, resolve, kNoAssemblies);
  REQUIRE(flat2);
  const assembly::FlatInstance* r2 = LeafOf(*flat2, armR);
  CHECK_FALSE(
      SamePoints(Vertices(r2->part->GetBodies(), r2->world), FlipY(leftAt)));
}

TEST_CASE("A connector frame on a mirrored part is the mirror image, made "
          "proper",
          "[assembly][mirror]") {
  const glm::dmat4 f =
      glm::translate(glm::dmat4(1.0), glm::dvec3(1, 2, 3)) *
      glm::mat4_cast(glm::angleAxis(0.7, glm::normalize(glm::dvec3(1, 1, 0))));
  const glm::dmat4 m = hand::MirroredFrame(f);
  CHECK(hand::IsProper(m));
  const glm::dvec3 o(m[3]), z(m[2]);
  CHECK(glm::length(o - FlipY(glm::dvec3(f[3]))) < 1e-12);
  CHECK(glm::length(z - FlipY(glm::dvec3(f[2]))) < 1e-12);
  // X negated, so the frame is right-handed again.
  CHECK(glm::length(glm::dvec3(m[0]) + FlipY(glm::dvec3(f[0]))) < 1e-12);
}

TEST_CASE("A reflection handed to the placement write-back is refused",
          "[assembly][mirror]") {
  glm::dvec3 p;
  glm::dquat q;
  CHECK_THROWS_AS(assembly::DecomposeRigid(hand::Reflection(), p, q),
                  std::logic_error);
  REQUIRE_NOTHROW(assembly::DecomposeRigid(
      glm::translate(glm::dmat4(1.0), glm::dvec3(1, 2, 3)), p, q));
  CHECK(p == glm::dvec3(1, 2, 3));
}

TEST_CASE("A rider on a mirrored plate sits in the reflected bore, its own "
          "hand",
          "[assembly][mirror]") {
  auto plate = BuildSeatPlate();
  auto screw = BuildBracket(); // any part: what is checked is its pose
  const assembly::PartResolver resolve = [&](uint64_t id, uint64_t) {
    return id == 1 ? plate.get() : screw.get();
  };
  // The seat's faces, by name: the plate's top (+Z normal at z = 5) and
  // the bore's round face.
  ElementRef top, bore;
  for (const Body& b : plate->GetBodies())
    for (const auto& [idx, name] : b.elementMap.names) {
      glm::dvec3 o, n, x;
      if (b.shape.FacePlane(idx, o, n, x) && n.z > 0.99 &&
          std::abs(o.z - 5.0) < 1e-9 &&
          b.createdBy == plate->GetFeature(0)->GetId())
        top = ElementRef{b.createdBy, name};
      else if (!b.shape.FacePlane(idx, o, n, x) &&
               b.shape.FaceAxis(idx, o, n, x))
        bore = ElementRef{b.createdBy, name};
    }
  REQUIRE(top.IsSet());
  REQUIRE(bore.IsSet());

  for (const bool mirrored : {false, true}) {
    AssemblyDocument asmDoc;
    Occurrence p;
    p.partId = 1;
    p.fixed = true;
    p.mirror = mirrored;
    const uint64_t pid = asmDoc.AddOccurrence(p);
    Occurrence r;
    r.partId = 2;
    r.attachedTo = pid;
    r.attachSeat.face = top;
    r.attachSeat.axis = bore;
    const uint64_t rid = asmDoc.AddOccurrence(r);
    int errored = 0;
    assembly::ApplyAttachments(asmDoc, resolve, nullptr, &errored);
    REQUIRE(errored == 0);
    const Occurrence* rider = asmDoc.FindById(rid);
    const glm::dvec3 want =
        mirrored ? glm::dvec3(10, -7, 5) : glm::dvec3(10, 7, 5);
    CHECK(glm::length(rider->position - want) < 1e-6);
    // It stands up the bore's axis, and it is NOT mirrored itself: a
    // right-hand thread stays one.
    const glm::dvec3 axis(rider->Rigid() * glm::dvec4(0, 0, 1, 0));
    CHECK(axis.z > 1.0 - 1e-9);
    CHECK_FALSE(rider->mirror);
    CHECK(hand::IsProper(rider->Rigid()));
  }
}

TEST_CASE("A bracket and its mirror at the exact symmetric pose touch and do "
          "not clash",
          "[assembly][mirror]") {
  // The bracket's plate runs y 0..20 from its XZ plane; its mirror runs
  // y -20..0. Touching along y = 0, overlapping nowhere: no phantom clash
  // from a reflected placement read back as some rotation.
  auto bracket = BuildBracket();
  const assembly::PartResolver resolve = [&](uint64_t, uint64_t) {
    return bracket.get();
  };
  AssemblyDocument asmDoc;
  Occurrence o;
  o.partId = 1;
  const uint64_t a = asmDoc.AddOccurrence(o);
  o.mirror = true;
  const uint64_t b = asmDoc.AddOccurrence(o);
  const auto flat = assembly::Flatten(asmDoc, resolve, kNoAssemblies);
  REQUIRE(flat);
  const assembly::FlatInstance* fa = LeafOf(*flat, a);
  const assembly::FlatInstance* fb = LeafOf(*flat, b);
  const auto v = Measure::InterferenceVolume(fa->part->GetBodies(), fa->world,
                                             fb->part->GetBodies(), fb->world);
  REQUIRE(v);
  CHECK_THAT(*v, WithinAbs(0.0, 1e-6));
  const auto c = Measure::ContactBetween(fa->part->GetBodies(), fa->world,
                                         fb->part->GetBodies(), fb->world);
  REQUIRE(c);
  CHECK_THAT(c->volume, WithinAbs(0.0, 1e-6));
  CHECK_THAT(c->distance, WithinAbs(0.0, 1e-6));

  // Moved 1 mm into each other, the overlap is the slab between: 10 x 1 x 5.
  asmDoc.FindById(b)->position = {0, 1, 0};
  const auto flat2 = assembly::Flatten(asmDoc, resolve, kNoAssemblies);
  const auto v2 = Measure::InterferenceVolume(
      LeafOf(*flat2, a)->part->GetBodies(), LeafOf(*flat2, a)->world,
      LeafOf(*flat2, b)->part->GetBodies(), LeafOf(*flat2, b)->world);
  REQUIRE(v2);
  CHECK_THAT(*v2, WithinAbs(50.0, 1e-4));
}

TEST_CASE("transform.mirror round-trips, and a mirrored sub-assembly is "
          "refused on load",
          "[assembly][mirror][io]") {
  Occurrence o;
  o.id = 3;
  o.name = "upright RH";
  o.partId = 7;
  o.mirror = true;
  const nlohmann::json j = DocumentIO::OccurrenceToJson(o);
  CHECK(j.at("transform").at("mirror") == true);
  CHECK(DocumentIO::OccurrenceFromJson(j).mirror);
  o.mirror = false;
  CHECK_FALSE(
      DocumentIO::OccurrenceToJson(o).at("transform").contains("mirror"));

  nlohmann::json sub = j;
  sub["ref_kind"] = "assembly";
  CHECK_THROWS_WITH(DocumentIO::OccurrenceFromJson(sub),
                    Catch::Matchers::ContainsSubstring("sub-assembly"));
  nlohmann::json bad = j;
  bad["transform"]["mirror"] = "yes";
  CHECK_THROWS(DocumentIO::OccurrenceFromJson(bad));
}

TEST_CASE("A part's mirrored copy is rebuilt when the part regenerates",
          "[assembly][mirror]") {
  auto bracket = BuildBracket();
  const Document* first = &bracket->Mirrored();
  CHECK(&bracket->Mirrored() == first); // cached
  CHECK(first->Version() == bracket->Version());
  CHECK(first->InstanceId() != bracket->InstanceId());
  bracket->Regenerate();
  const Document& again = bracket->Mirrored();
  CHECK(again.Version() == bracket->Version());
  CHECK(SamePoints(Vertices(again.GetBodies(), glm::dmat4(1.0)),
                   FlipY(Vertices(bracket->GetBodies(), glm::dmat4(1.0)))));
}
