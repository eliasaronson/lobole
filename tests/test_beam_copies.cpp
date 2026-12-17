// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A frame whose tubes are mirrored or patterned copies
// (docs/tube/README.md#where-a-copy-runs): the beam study of one drawn in
// part and copied is the study of the same frame drawn whole, member by
// member, and a tube whose place no path gives is refused naming it.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "core/Document.h"
#include "core/features/BooleanFeature.h"
#include "core/features/CopeFeature.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/SplitFeature.h"
#include "core/fem/FemBeamStudy.h"
#include "core/fem/FemSolver.h"
#include "core/tube/CutList.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace fem::beam;
using Catch::Approx;

namespace {

constexpr double kOd = 25.4, kWall = 1.65, kRadius = 60.0;
using Points = std::vector<glm::dvec3>;

uint64_t Add(Document& doc, std::unique_ptr<Feature> f) {
  Feature* raw = f.get();
  doc.AddFeature(std::move(f));
  return raw->GetId();
}

uint64_t Tube(Document& doc, const std::string& name, const Points& points,
              double od = kOd, ExtrudeMode mode = ExtrudeMode::NewBody) {
  auto curve =
      std::make_unique<CurveFeature>(name + " CL", Curve3DKind::BentPath);
  curve->points = points;
  curve->radius = kRadius;
  const uint64_t path = Add(doc, std::move(curve));
  auto pipe = std::make_unique<PipeFeature>(name, path, od, kWall, mode);
  pipe->SetMaterial("steel_4130_normalized");
  return Add(doc, std::move(pipe));
}

uint64_t Mirror(Document& doc, const std::string& name,
                std::vector<uint64_t> of, PlaneType plane,
                uint64_t planeId = 0) {
  auto p = std::make_unique<PatternFeature>(name, PatternKind::Mirror, 0);
  p->sources = std::move(of);
  p->allBodies = p->sources.empty();
  p->basePlane = plane;
  p->planeId = planeId;
  return Add(doc, std::move(p));
}

uint64_t Row(Document& doc, const std::string& name, uint64_t of, int count,
             double spacing, AxisRef::Kind along) {
  auto p = std::make_unique<PatternFeature>(name, PatternKind::Linear, of);
  p->count = count;
  p->spacing = spacing;
  p->axis.kind = along;
  return Add(doc, std::move(p));
}

uint64_t Ring(Document& doc, const std::string& name, uint64_t of, int count,
              double stepDeg) {
  auto p = std::make_unique<PatternFeature>(name, PatternKind::Circular, of);
  p->count = count;
  p->angleDeg = stepDeg;
  p->axis.kind = AxisRef::Kind::Z;
  return Add(doc, std::move(p));
}

void Built(Document& doc) {
  const bool ok = doc.Regenerate();
  for (size_t i = 0; i < doc.FeatureCount(); i++) {
    INFO(doc.GetFeature(i)->GetName() << ": " << doc.GetFeature(i)->GetError());
    CHECK(doc.GetFeature(i)->GetError().empty());
  }
  REQUIRE(ok);
}

Points Reflected(Points p, int axis) {
  for (glm::dvec3& q : p)
    q[axis] = -q[axis];
  return p;
}
Points Moved(Points p, glm::dvec3 by) {
  for (glm::dvec3& q : p)
    q += by;
  return p;
}
Points Turned(Points p, double deg) {
  const double a = deg * M_PI / 180.0;
  for (glm::dvec3& q : p)
    q = {q.x * std::cos(a) - q.y * std::sin(a),
         q.x * std::sin(a) + q.y * std::cos(a), q.z};
  return p;
}

fem::Load At(uint64_t id, fem::LoadType type, glm::dvec3 p,
             glm::dvec3 force = glm::dvec3(0.0), const std::string& in = "") {
  fem::Load l;
  l.id = id;
  l.type = type;
  l.loadCase = in;
  l.pointsMm.push_back({ExprValue(p.x), ExprValue(p.y), ExprValue(p.z)});
  if (glm::length(force) > 0.0) {
    l.direction = glm::normalize(force);
    l.magnitude = glm::length(force);
  }
  return l;
}

std::shared_ptr<const StudyRun> Solved(const Document& doc,
                                       const fem::Study& study) {
  fem::StudyRuntime rt;
  std::string err;
  const bool ok = RunBeamStudy(doc, study, rt, &err);
  INFO(err);
  REQUIRE(ok);
  return rt.beam;
}

// `copied` answers as `whole`: every probe's motion, every reaction, every
// member's forces, ratios and energy, and the mass. `names` gives each
// member of `whole` its name in `copied`.
void SameFrame(const Document& whole, const Document& copied,
               const fem::Study& study, const Points& probes,
               const std::map<std::string, std::string>& names) {
  const auto a = Solved(whole, study), b = Solved(copied, study);
  REQUIRE(a->model.members.size() == names.size());
  REQUIRE(b->model.members.size() == names.size());
  CHECK(b->model.notModelled.empty());
  CHECK(b->model.joints.size() == a->model.joints.size());
  CHECK(b->model.unattached.size() == a->model.unattached.size());
  CHECK(b->model.MassKg() == Approx(a->model.MassKg()).epsilon(1e-9));
  REQUIRE(a->solution.cases.size() == b->solution.cases.size());
  for (size_t c = 0; c < a->solution.cases.size(); c++) {
    const CaseResult &ra = a->solution.cases[c], &rb = b->solution.cases[c];
    INFO("case " << ra.name);
    double most = 0.0;
    for (const auto& u : ra.u)
      most = std::max(most, glm::length(glm::dvec3(u[0], u[1], u[2])));
    REQUIRE(most > 0.01);
    for (const glm::dvec3& p : probes) {
      double da = 0.0, db = 0.0;
      const int na = NearestNode(a->model, p, &da);
      const int nb = NearestNode(b->model, p, &db);
      INFO("at " << p.x << ", " << p.y << ", " << p.z);
      CHECK(da < 1e-6);
      CHECK(db < 1e-6);
      for (int k = 0; k < 3; k++)
        CHECK(rb.u[nb][k] == Approx(ra.u[na][k]).margin(1e-7 * most));
    }
    REQUIRE(ra.reactions.size() == rb.reactions.size());
    for (size_t i = 0; i < ra.reactions.size(); i++)
      for (int k = 0; k < 6; k++)
        CHECK(rb.reactions[i].second[k] ==
              Approx(ra.reactions[i].second[k]).margin(k < 3 ? 1e-4 : 1e-2));
    const std::vector<MemberPeak> pa = MemberPeaks(a->model, ra),
                                  pb = MemberPeaks(b->model, rb);
    for (const auto& [drawn, copy] : names) {
      INFO("member " << drawn << " as " << copy);
      const int i = a->model.FindMember(drawn), j = b->model.FindMember(copy);
      REQUIRE(i >= 0);
      REQUIRE(j >= 0);
      CHECK(pb[j].axialMax == Approx(pa[i].axialMax).margin(1e-4));
      CHECK(pb[j].axialMin == Approx(pa[i].axialMin).margin(1e-4));
      CHECK(pb[j].moment == Approx(pa[i].moment).margin(1e-2));
      CHECK(pb[j].torque == Approx(pa[i].torque).margin(1e-2));
      CHECK(pb[j].combined == Approx(pa[i].combined).margin(1e-5));
      CHECK(pb[j].strainEnergyMJ ==
            Approx(pa[i].strainEnergyMJ).margin(1e-6 * most));
      const MemberRatios qa = RatiosOf(a->model.members[i], pa[i], {});
      const MemberRatios qb = RatiosOf(b->model.members[j], pb[j], {});
      REQUIRE(qa.stress.has_value());
      REQUIRE(qb.stress.has_value());
      CHECK(*qb.stress == Approx(*qa.stress).margin(1e-7));
      REQUIRE(qa.buckling.has_value() == qb.buckling.has_value());
      if (qa.buckling)
        CHECK(*qb.buckling == Approx(*qa.buckling).margin(1e-7));
    }
  }
}

// Half a frame on y > 0, nothing of it symmetric fore and aft: a leg bent
// twice out of one plane (a left hand and a right hand of it), half a cross
// tube that ends on the mirror plane, and a brace that meets its reflection
// there at an angle.
const Points kLeg = {
    {-150, 320, 0}, {0, 300, 250}, {0, 200, 500}, {60, 200, 700}};
const Points kHalfCross = {{60, 0, 700}, {60, 200, 700}};
const Points kBrace = {{300, 0, 0}, {0, 300, 250}};

fem::Study LeftAndRight() {
  fem::Study s;
  s.id = 1;
  s.model = fem::StudyModel::Beam;
  for (const char* name : {"both", "right only"}) {
    fem::LoadCase c;
    c.name = name;
    s.loadCases.push_back(c);
  }
  using T = fem::LoadType;
  s.loads = {
      At(1, T::Fixed, kLeg[0]), At(2, T::Fixed, Reflected(kLeg, 1)[0]),
      At(3, T::Pinned, kBrace[0]),
      At(4, T::Force, kLeg[3], {300, 0, -900}, "both"),
      At(5, T::Force, Reflected(kLeg, 1)[3], {300, 0, -900}, "both"),
      // Picked on the copy alone.
      At(6, T::Force, Reflected(kLeg, 1)[3], {250, 400, -700}, "right only")};
  s.gravity = {0, 0, -9.81};
  return s;
}

std::string RefusalOf(const Document& doc) {
  fem::Study s;
  s.id = 1;
  s.model = fem::StudyModel::Beam;
  s.loads = {At(1, fem::LoadType::Fixed, {0, 100, 0}),
             At(2, fem::LoadType::Force, {0, 100, 300}, {100, 0, 0})};
  for (fem::Load& l : s.loads)
    l.link = true;
  fem::StudyRuntime rt;
  std::string err;
  REQUIRE_FALSE(RunBeamStudy(doc, s, rt, &err));
  const std::vector<fem::StudyProblem> check = CheckBeamStudy(doc, s);
  REQUIRE(check.size() == 1);
  CHECK(check[0].message == err);
  return err;
}

bool Says(const std::string& text, const std::string& part) {
  return text.find(part) != std::string::npos;
}

} // namespace

TEST_CASE("Beam copies: half a frame mirrored is the frame drawn whole",
          "[fem][beam][tube]") {
  Document whole;
  Tube(whole, "Leg L", kLeg);
  Tube(whole, "Leg R", Reflected(kLeg, 1));
  Tube(whole, "Cross", {Reflected(kHalfCross, 1)[1], kHalfCross[1]});
  Tube(whole, "Brace L", kBrace);
  Tube(whole, "Brace R", Reflected(kBrace, 1));
  Built(whole);

  for (const std::string how : {"sources", "all bodies", "one by one",
                                "a datum plane", "drawn past the plane"}) {
    INFO(how);
    Document half;
    const uint64_t leg = Tube(half, "Leg", kLeg);
    Points halfCross = kHalfCross;
    if (how == "drawn past the plane")
      halfCross[0].y = -12.0;
    const uint64_t cross = Tube(half, "Cross", halfCross);
    const uint64_t brace = Tube(half, "Brace", kBrace);
    if (how == "all bodies") {
      Mirror(half, "Right side", {}, PlaneType::XZ);
    } else if (how == "one by one") {
      for (const uint64_t id : {leg, cross, brace})
        Mirror(half, "Right of " + std::to_string(id), {id}, PlaneType::XZ);
    } else if (how == "a datum plane") {
      auto d =
          std::make_unique<DatumPlaneFeature>("Middle", DatumPlaneKind::Offset);
      d->basePlane = PlaneType::XZ;
      d->offset = 0.0;
      const uint64_t plane = Add(half, std::move(d));
      Mirror(half, "Right side", {leg, cross, brace}, PlaneType::XY, plane);
    } else {
      Mirror(half, "Right side", {leg, cross, brace}, PlaneType::XZ);
    }
    Built(half);
    // The cross tube and the braces are each one solid with their
    // reflection; the cross is one tube, the braces are two.
    REQUIRE(half.GetBodies().size() == 4);
    SameFrame(whole, half, LeftAndRight(),
              {kLeg[3], Reflected(kLeg, 1)[3], kBrace[0]},
              {{"Leg L", "Leg"},
               {"Leg R", "Leg #m"},
               {"Cross", "Cross"},
               {"Brace L", "Brace"},
               {"Brace R", "Brace #2"}});
  }
}

TEST_CASE("Beam copies: a mirrored bent tube runs where its metal is, the "
          "other hand of its path",
          "[fem][beam][tube]") {
  Document doc;
  const uint64_t leg = Tube(doc, "Leg", kLeg);
  Mirror(doc, "Other", {leg}, PlaneType::XZ);
  Built(doc);
  const PartMembers part = MembersOfPart(doc);
  REQUIRE(part.refused.empty());
  REQUIRE(part.members.size() == 2);
  const auto &a = part.members[0].frame, &b = part.members[1].frame;
  REQUIRE(a.path.size() == b.path.size());
  for (size_t i = 0; i < a.path.size(); i++) {
    const glm::dvec3 want(a.path[i].x, -a.path[i].y, a.path[i].z);
    CHECK(glm::length(b.path[i] - want) < 1e-9);
  }
  // The middle of every chord is inside the copy's own bore, not the
  // original's.
  REQUIRE(doc.GetBodies().size() == 2);
  glm::dvec3 lo, hi;
  doc.GetBodies()[1].shape.GetBoundingBox(lo, hi, true);
  for (const glm::dvec3& p : b.path) {
    CHECK(p.y <= hi.y + 1e-6);
    CHECK(p.y >= lo.y - 1e-6);
  }
  REQUIRE(a.corners.size() == 2);
  REQUIRE(b.corners.size() == 2);
  for (size_t i = 0; i < 2; i++) {
    CHECK(glm::length(b.corners[i] - Reflected({a.corners[i]}, 1)[0]) < 1e-9);
    CHECK(b.bends[i].rollDeg == Approx(a.bends[i].rollDeg));
    CHECK(b.bends[i].straightBefore == Approx(a.bends[i].straightBefore));
  }
}

TEST_CASE("Beam copies: a patterned frame is the frame drawn whole",
          "[fem][beam][tube]") {
  // Bents 60 mm apart, closer than two diameters and a half: each rung is
  // coped to its own post and not to the next bent's.
  const Points post = {{0, 100, 0}, {0, 100, 300}};
  const Points rung = {{0, 100, 200}, {0, 400, 260}};
  const Points tie = {{0, 400, 260}, {0, 520, 0}};
  const double pitch = 60.0;
  Document whole, row;
  std::map<std::string, std::string> names;
  fem::Study s;
  s.id = 1;
  s.model = fem::StudyModel::Beam;
  Points probes;
  for (int k = 0; k < 3; k++) {
    const glm::dvec3 by(k * pitch, 0, 0);
    const std::string n = std::to_string(k + 1);
    const uint64_t p = Tube(whole, "Post " + n, Moved(post, by));
    const uint64_t r = Tube(whole, "Rung " + n, Moved(rung, by));
    Tube(whole, "Tie " + n, Moved(tie, by));
    auto cope =
        std::make_unique<CopeFeature>("Fit " + n, r, std::vector<uint64_t>{p});
    cope->gap = 0.05;
    Add(whole, std::move(cope));
    s.loads.push_back(At(10 + k, fem::LoadType::Fixed, Moved(post, by)[0]));
    s.loads.push_back(At(20 + k, fem::LoadType::Fixed, Moved(tie, by)[1]));
    probes.push_back(Moved(rung, by)[1]);
  }
  // The last bent alone is pushed, sideways too.
  s.loads.push_back(At(30, fem::LoadType::Force, probes[2], {500, 100, -800}));
  Built(whole);

  const uint64_t p = Tube(row, "Post", post);
  const uint64_t r = Tube(row, "Rung", rung);
  const uint64_t t = Tube(row, "Tie", tie);
  auto cope = std::make_unique<CopeFeature>("Fit", r, std::vector<uint64_t>{p});
  cope->gap = 0.05;
  Add(row, std::move(cope));
  Row(row, "Posts", p, 3, pitch, AxisRef::Kind::X);
  Row(row, "Rungs", r, 3, pitch, AxisRef::Kind::X);
  Row(row, "Ties", t, 3, pitch, AxisRef::Kind::X);
  Built(row);
  // Which instance a body is, is the kernel's order: named by where it is.
  for (const char* kind : {"Post", "Rung", "Tie"})
    for (int k = 0; k < 3; k++)
      for (const Body& b : row.GetBodies()) {
        glm::dvec3 lo, hi;
        b.shape.GetBoundingBox(lo, hi);
        if (Says(b.name, kind) && std::abs(0.5 * (lo.x + hi.x) - k * pitch) < 1)
          names[std::string(kind) + " " + std::to_string(k + 1)] = b.name;
      }
  REQUIRE(names.size() == 9);
  SameFrame(whole, row, s, probes, names);
}

TEST_CASE("Beam copies: a tripod of circular copies, and a row of it "
          "mirrored",
          "[fem][beam][tube]") {
  // Three legs meeting at the top, one solid; then two of them, mirrored
  // across a plane clear of them: a pattern of a pattern of a pattern.
  const Points leg = {{200, 40, 0}, {0, 0, 400}};
  Document whole, copied;
  fem::Study s;
  s.id = 1;
  s.model = fem::StudyModel::Beam;
  s.gravity = {0, 0, -9.81};
  Points probes;
  const uint64_t seed = Tube(copied, "Leg", leg);
  const uint64_t ring = Ring(copied, "Tripod", seed, 3, 120.0);
  const uint64_t pair = Row(copied, "Pair", ring, 2, 700.0, AxisRef::Kind::X);
  auto d = std::make_unique<DatumPlaneFeature>("Far", DatumPlaneKind::Offset);
  d->basePlane = PlaneType::XZ;
  d->offset = 600.0;
  const uint64_t plane = Add(copied, std::move(d));
  Mirror(copied, "Far side", {pair}, PlaneType::XY, plane);
  Built(copied);
  REQUIRE(copied.GetBodies().size() == 4);
  const auto* far =
      dynamic_cast<const DatumPlaneFeature*>(copied.FindFeatureById(plane));
  const double y = far->OutputPlane().GetOrigin().y;
  REQUIRE(std::abs(y) == Approx(600.0));

  uint64_t id = 1;
  for (const bool mirrored : {false, true})
    for (int i = 0; i < 2; i++) {
      for (int k = 0; k < 3; k++) {
        Points p = Moved(Turned(leg, 120.0 * k), {700.0 * i, 0, 0});
        if (mirrored)
          p = Moved(Reflected(p, 1), {0, 2.0 * y, 0});
        Tube(whole,
             "Leg " + std::to_string(i) + std::to_string(k) +
                 (mirrored ? "m" : ""),
             p);
        s.loads.push_back(At(id++, fem::LoadType::Fixed, p[0]));
        if (k == 0) {
          probes.push_back(p[1]);
          s.loads.push_back(
              At(id++, fem::LoadType::Force, p[1],
                 {100.0 + 300.0 * i, mirrored ? 900.0 : 50.0, -500.0}));
        }
      }
    }
  Built(whole);
  // Each member by its foot, which no two share.
  const auto a = Solved(whole, s), b = Solved(copied, s);
  REQUIRE(b->model.members.size() == 12);
  std::map<std::string, std::string> names;
  for (const ModelMember& m : a->model.members)
    for (const ModelMember& n : b->model.members)
      if (glm::length(m.path.front() - n.path.front()) < 1e-6)
        names[m.body] = n.body;
  REQUIRE(names.size() == 12);
  SameFrame(whole, copied, s, probes, names);
}

TEST_CASE("Beam copies: a tube across the mirror plane is one member, once",
          "[fem][beam][tube]") {
  Document doc;
  Tube(doc, "Cross", {{0, -200, 300}, {0, 200, 300}});
  Tube(doc, "Leg", {{0, 200, 0}, {0, 200, 300}});
  Mirror(doc, "Right", {}, PlaneType::XZ);
  Built(doc);
  const PartMembers part = MembersOfPart(doc);
  CHECK(part.refused.empty());
  CHECK(part.members.size() == 3);
}

TEST_CASE("Beam copies: the cut list orders a copy at its own length, and a "
          "half fused to its reflection as one tube",
          "[tube]") {
  Document doc;
  const uint64_t brace = Tube(doc, "Brace", {{0, 100, 0}, {150, 400, 260}});
  const uint64_t half = Tube(doc, "Cross", kHalfCross, 19.05);
  Mirror(doc, "Right", {brace, half}, PlaneType::XZ);
  Built(doc);
  const std::vector<tube::MemberRow> rows = tube::Members(doc);
  REQUIRE(rows.size() == 2);
  CHECK(rows[0].quantity == 2);
  CHECK(rows[0].cutLength ==
        Approx(std::sqrt(150.0 * 150 + 300 * 300 + 260 * 260)).epsilon(1e-4));
  CHECK(rows[1].quantity == 1);
  CHECK(rows[1].cutLength == Approx(400.0).epsilon(1e-6));
}

TEST_CASE("Beam copies: a tube whose place no path gives is refused, naming "
          "it and the feature",
          "[fem][beam][tube]") {
  const Points post = {{0, 100, 0}, {0, 100, 300}};
  SECTION("a piece of a Split") {
    Document doc;
    auto split = std::make_unique<SplitFeature>("Saw", Tube(doc, "Post", post));
    split->basePlane = PlaneType::XY;
    split->offset = 120.0;
    Add(doc, std::move(split));
    Built(doc);
    const std::string why = RefusalOf(doc);
    INFO(why);
    CHECK(Says(why, "'Saw 1'"));
    CHECK(Says(why, "Split 'Saw'"));
    CHECK(Says(why, "Pipe 'Post'"));
  }
  SECTION("two Pipes in one solid, by a Boolean or an Add") {
    const Points rung = {{0, 100, 200}, {0, 400, 200}};
    for (const bool boolean : {true, false}) {
      Document doc;
      const uint64_t a = Tube(doc, "Post", post);
      const uint64_t b =
          Tube(doc, "Rung", rung, kOd,
               boolean ? ExtrudeMode::NewBody : ExtrudeMode::Add);
      if (boolean)
        Add(doc,
            std::make_unique<BooleanFeature>("Weld", a, b, BooleanOp::Union));
      Built(doc);
      const std::string why = RefusalOf(doc);
      INFO(why);
      CHECK(Says(why, "two Pipes in one solid"));
      CHECK(Says(why, "'Post'"));
      CHECK(Says(why, "'Rung'"));
    }
  }
  SECTION("copies that cross") {
    Document doc;
    const uint64_t bar = Tube(doc, "Bar", {{-200, 0, 100}, {200, 0, 100}});
    Ring(doc, "Cross", bar, 2, 90.0);
    Built(doc);
    const std::string why = RefusalOf(doc);
    INFO(why);
    CHECK(Says(why, "Pattern 'Cross'"));
    CHECK(Says(why, "Pipe 'Bar'"));
  }
  SECTION("a tube of another part") {
    Document source;
    Tube(source, "Post", {{0, 100, 0}, {0, 100, 200}, {0, 300, 400}});
    Built(source);
    for (const bool ghost : {false, true}) {
      Document doc;
      Tube(doc, "Rail", {{-300, 0, 0}, {300, 0, 0}});
      auto d = std::make_unique<DerivedFeature>("Bought", 7);
      d->sourceName = "Hoop";
      d->reference = ghost;
      REQUIRE(derived::TakeSnapshot(*d, source, doc).empty());
      Add(doc, std::move(d));
      Built(doc);
      const PartMembers part = MembersOfPart(doc);
      INFO(part.refused);
      if (ghost) {
        CHECK(part.refused.empty());
        CHECK(part.notModelled.empty());
        continue;
      }
      CHECK(Says(part.refused, "'Post'"));
      CHECK(Says(part.refused, "Derived 'Bought'"));
      CHECK(RefusalOf(doc) == part.refused);
    }
  }
}
