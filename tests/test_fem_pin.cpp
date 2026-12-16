// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The pin support and the support-edge flag
// (docs/simulation/README.md#pin-supports,
// docs/simulation/README.md#a-peak-on-a-supports-edge). Each is checked by
// its outcome: a pinned lug against the textbook's bearing and net-section
// stresses, a lever's two pin reactions against its statics, the clamp's
// spike that a pin does not have, and the refusals that keep a mechanism
// from being solved.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "MemoryRefusal.h"
#include "cad/CADMaterials.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/features/BooleanFeature.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "core/fem/FemTopo.h"
#include "study_fixtures.h"
#include "topo_testmesh.h"
#ifdef HAVE_FEM_SOLVER
#include "core/fem/FemSolverInternal.h"
#endif

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

// A plate `length` x `width` x `thick` (x, y, z from the origin) with a
// through hole of diameter `d` at each of `holesX` (on y = width/2).
struct Plate {
  Document doc;
  std::vector<ElementRef> bores; // in holesX order
  ElementRef endX0, endX1;       // the faces at x = 0 and x = length
  ElementRef top;                // z = thick
};

std::unique_ptr<Plate> MakePlate(double length, double width, double thick,
                                 double d, const std::vector<double>& holesX,
                                 const char* material = "pla") {
  auto p = std::make_unique<Plate>();
  Document& doc = p->doc;
  auto box = std::make_unique<BoxFeature>("Plate", glm::dvec3(0), length, width,
                                          thick);
  box->SetMaterial(material);
  doc.AddFeature(std::move(box));
  uint64_t solid = doc.GetFeature(0)->GetId();
  for (double x : holesX) {
    doc.AddFeature(std::make_unique<CylinderFeature>(
        "Hole", glm::dvec3(x, width / 2, -1.0), glm::dvec3(0, 0, 1), d / 2,
        thick + 2.0));
    const uint64_t tool = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(std::make_unique<BooleanFeature>("Bore", solid, tool,
                                                    BooleanOp::Subtract));
    solid = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  }
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];
  p->bores.resize(holesX.size());
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    REQUIRE(info.has_value());
    const ElementRef ref{body.createdBy, name};
    if (info->kind == "cylinder") {
      for (size_t i = 0; i < holesX.size(); ++i)
        if (std::abs(info->centroid.x - holesX[i]) < 1e-3)
          p->bores[i] = ref;
    } else if (std::abs(info->centroid.x) < 1e-6) {
      p->endX0 = ref;
    } else if (std::abs(info->centroid.x - length) < 1e-6) {
      p->endX1 = ref;
    } else if (std::abs(info->centroid.z - thick) < 1e-6) {
      p->top = ref;
    }
  }
  for (const ElementRef& b : p->bores)
    REQUIRE_FALSE(b.name.empty());
  REQUIRE_FALSE(p->endX0.name.empty());
  REQUIRE_FALSE(p->endX1.name.empty());
  return p;
}

fem::Load Support(Document& doc, fem::LoadType type, const ElementRef& face,
                  bool fixRotation = false) {
  fem::Load l;
  l.id = doc.AllocateId();
  l.type = type;
  l.face = face;
  l.fixRotation = fixRotation;
  return l;
}

fem::Load Force(Document& doc, const ElementRef& face, double n,
                const glm::dvec3& dir) {
  fem::Load l;
  l.id = doc.AllocateId();
  l.type = fem::LoadType::Force;
  l.face = face;
  l.magnitude = n;
  l.direction = dir;
  return l;
}

// The solving cases need a mesh: a build without Netgen refuses every one
// ("built without FEM support"), which test_fem.cpp checks. Only the
// refusals that come before the mesh run there.
#ifdef HAVE_NETGEN
const fem::FemResults::SupportReaction* ReactionOf(const fem::FemResults& r,
                                                   uint64_t id) {
  for (const auto& sr : r.reactions)
    if (sr.support == id)
      return &sr;
  return nullptr;
}

double YieldOf(const char* material) {
  return CADMaterials::MaterialLibrary::GetMaterial(
             CADMaterials::MaterialLibrary::MaterialTypeFromString(material))
      .yieldMPa;
}
#endif // HAVE_NETGEN

} // namespace

#ifdef HAVE_NETGEN

// A lug: a plate with a hole near one end, held by a pin in the hole and
// pulled from the other end. The pin pushes on the half of the bore between
// the hole and the lug's end; the textbook reads the bearing stress as
// F / (d t) over the projected area, its peak under a cosine distribution
// as (4/pi) F / (d t), and the net section across the hole as
// F / ((w - d) t), raised by the hole's concentration at its sides.
TEST_CASE("a pinned lug bears on the loaded half of its bore",
          "[fem][pin][run]") {
  MEMORY_CEILING(0.077, 0, 9700);
  const double L = 60.0, w = 20.0, t = 4.0, d = 8.0, x0 = 12.0, F = 400.0;
  auto p = MakePlate(L, w, t, d, {x0}, "steel");
  Document& doc = p->doc;
  fem::Study s = NewStudy(doc, "Lug");
  s.meshSize = 1.6;
  // One pin alone leaves the lug free to turn on it, so it is held from
  // turning; the pull passes through the axis, so that holds nothing.
  s.loads.push_back(Support(doc, fem::LoadType::Pin, p->bores[0], true));
  s.loads.push_back(Force(doc, p->endX1, F, glm::dvec3(1, 0, 0)));
  const uint64_t pinId = s.loads[0].id;
  fem::StudyRuntime rt;
  std::string err;
  const bool ok = fem::RunStudy(doc, s, rt, &err);
  INFO(err);
  REQUIRE(ok);
  const fem::StudyBodyResult& b = rt.bodies[0];
  const fem::FemResults& r = b.results;

  // The pin carries the whole pull, against it.
  const auto* sr = ReactionOf(r, pinId);
  REQUIRE(sr);
  CHECK(sr->type == fem::LoadType::Pin);
  CHECK_THAT(sr->forceN.x, WithinRel(-F, 1e-4));
  CHECK_THAT(sr->forceN.y, WithinAbs(0.0, 1e-4 * F));
  CHECK_THAT(sr->forceN.z, WithinAbs(0.0, 1e-4 * F));
  // On about half of the bore: a pin in a hole of its own size touches the
  // half it is pressed against, not the far one.
  const double frac = sr->contactAreaMm2 / sr->faceAreaMm2;
  INFO("contact fraction " << frac);
  CHECK(frac > 0.35);
  CHECK(frac < 0.65);

  // Where it bears: the radial stress on the bore, read at its nodes, is
  // compressive on the side towards the lug's end (x < x0) and nothing on
  // the far side. Its peak against the cosine distribution's (4/pi) F/(dt).
  const glm::dvec3 axisO(x0, w / 2, 0.0);
  double peakBearing = 0.0, farSide = 0.0;
  // The net section's stress at the hole's sides (x = x0, y = w/2 +- d/2).
  double sideStress = 0.0;
  for (size_t n = 0; n < b.mesh.nodes.size(); ++n) {
    const glm::dvec3 x = b.mesh.nodes[n];
    glm::dvec3 rv = x - axisO;
    rv.z = 0.0;
    const double rr = glm::length(rv);
    if (std::abs(rr - d / 2) > 1e-3 || x.z < 0.5 || x.z > t - 0.5)
      continue; // on the bore, off its rims
    const glm::dvec3 m = rv / rr;
    const double sigRR = fem::NormalStress(r.stress[n], m);
    if (m.x < -0.7)
      peakBearing = std::max(peakBearing, -sigRR);
    if (m.x > 0.7)
      farSide = std::max(farSide, std::abs(sigRR));
    if (std::abs(m.x) < 0.2)
      sideStress = std::max(sideStress, r.stress[n][0]);
  }
  const double bearing = F / (d * t);
  const double net = F / ((w - d) * t);
  INFO("peak bearing " << peakBearing << " MPa, (4/pi) F/(dt) "
                       << 4.0 / std::numbers::pi * bearing << "; far side "
                       << farSide << "; hole side " << sideStress
                       << " MPa against the net section's " << net);
  CHECK(peakBearing > 0.9 * bearing);
  CHECK(peakBearing < 2.0 * bearing);
  CHECK(farSide < 0.15 * peakBearing);
  // A pin-loaded lug's concentration on the net section is about 2-3
  // (Peterson, d/w = 0.4); the sides carry it, and no more.
  CHECK(sideStress > 1.5 * net);
  CHECK(sideStress < 4.0 * net);
}

// The case the support was built for: a printed lever hung on two pins and
// pushed down at its end. Statics says what each pin carries; the clamp
// says something else, on the rim of a bore, and is flagged for it.
TEST_CASE("a lever on two pins: reactions balance the load and the clamp's "
          "spike is gone",
          "[fem][pin][run][slow][asan_slow]") {
  MEMORY_CEILING(0.29, 0, 43000);
  const double L = 100.0, w = 12.0, t = 6.0, d = 5.0, x1 = 8.0, x2 = 30.0,
               F = 20.0;
  auto p = MakePlate(L, w, t, d, {x1, x2}, "pla");
  Document& doc = p->doc;
  const double xF = L; // the force acts on the end face
  const auto solve = [&](fem::LoadType type, double boreSize,
                         fem::StudyRuntime& rt) {
    fem::Study s =
        NewStudy(doc, type == fem::LoadType::Pin ? "Pins" : "Clamps");
    s.meshSize = 2.0;
    // The bores' sizes below ARE the comparison: a run that refined round
    // its peak (converge: auto, the default) would refine the coarse one
    // as far as the time allows, and the clamp's spike then reads against
    // the machine's load, not the mesh.
    s.converge = fem::ConvergeMode::Never;
    for (const ElementRef& bore : p->bores)
      s.refinements.push_back({bore, ExprValue{boreSize}, 0});
    s.loads.push_back(Support(doc, type, p->bores[0]));
    s.loads.push_back(Support(doc, type, p->bores[1]));
    s.loads.push_back(Force(doc, p->endX1, F, glm::dvec3(0, -1, 0)));
    std::string err;
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO(err);
    REQUIRE(ok);
    return std::make_pair(s.loads[0].id, s.loads[1].id);
  };

  fem::StudyRuntime pinned, clamped, pinnedFine, clampedFine;
  const auto [p1, p2] = solve(fem::LoadType::Pin, 1.0, pinned);
  solve(fem::LoadType::Fixed, 1.0, clamped);
  solve(fem::LoadType::Pin, 0.5, pinnedFine);
  solve(fem::LoadType::Fixed, 0.5, clampedFine);
  const fem::FemResults& r = pinned.bodies[0].results;

  // Statics: about pin 1, R2 (x2 - x1) = F (xF - x1); R1 + R2 = F.
  const double R2 = F * (xF - x1) / (x2 - x1);
  const double R1 = R2 - F;
  const auto* a = ReactionOf(r, p1);
  const auto* b = ReactionOf(r, p2);
  REQUIRE(a);
  REQUIRE(b);
  INFO("pin reactions y " << a->forceN.y << ", " << b->forceN.y << "; statics "
                          << -R1 << ", " << R2);
  const glm::dvec3 sum = a->forceN + b->forceN + glm::dvec3(0, -F, 0);
  CHECK(glm::length(sum) < 1e-4 * F);
  // And their moments answer the load's: the end face's uniform push acts
  // at its middle, (L, w/2, t/2), about the part's origin.
  REQUIRE(a->hasMoment);
  REQUIRE(b->hasMoment);
  const glm::dvec3 load =
      glm::cross(glm::dvec3(xF, w / 2, t / 2), glm::dvec3(0, -F, 0));
  INFO("pin moments " << a->momentNmm.z << ", " << b->momentNmm.z
                      << "; the load's " << load.z);
  CHECK(glm::length(a->momentNmm + b->momentNmm + load) < 1e-4 * F * L);
  CHECK_THAT(a->forceN.y, WithinRel(-R1, 0.01));
  CHECK_THAT(b->forceN.y, WithinRel(R2, 0.01));
  // Each pin presses on about half its bore, not all of it.
  CHECK(a->contactAreaMm2 < 0.7 * a->faceAreaMm2);
  CHECK(b->contactAreaMm2 < 0.7 * b->faceAreaMm2);

  // Bending at pin 2 across the bored section, M c / I, governs the lever.
  const double M = F * (xF - x2);
  const double I = t * (w * w * w - d * d * d) / 12.0;
  const double bend = M * (w / 2) / I;
  const double yield = YieldOf("pla");
  const auto peak = [](const fem::StudyRuntime& rt) {
    return rt.bodies[0].results.maxVonMises;
  };
  const double pin0 = peak(pinned), pin1 = peak(pinnedFine);
  const double clamp0 = peak(clamped), clamp1 = peak(clampedFine);
  INFO("peak von Mises, bores meshed at 1.0 / 0.5 mm: pinned "
       << pin0 << " / " << pin1 << " MPa (FoS " << yield / pin1 << "), clamped "
       << clamp0 << " / " << clamp1 << " MPa (FoS " << yield / clamp1
       << "); M c / I " << bend);
  WARN("lever: pinned " << pin0 << " / " << pin1 << " MPa, clamped " << clamp0
                        << " / " << clamp1 << " MPa, Mc/I " << bend
                        << " MPa, yield " << yield);
  // The pin's peak is the lever's bending, and holds still as the bores'
  // mesh is refined.
  CHECK(pin1 < 1.6 * bend);
  CHECK(pin1 > 0.8 * bend);
  CHECK(std::abs(pin1 - pin0) < 0.03 * pin0);
  // The clamp's grows with the mesh: it sits on a bore's rim, where a clamp
  // is a singularity, and is flagged for it.
  CHECK(clamp1 > 1.05 * clamp0);
  CHECK(clamp1 > pin1);
  const auto& edge = clampedFine.bodies[0].results.supportEdgePeak;
  CHECK(edge.flagged);
  CHECK(edge.type == fem::LoadType::Fixed);
  CHECK(edge.awayMPa < clamp1);
}

// The flag on its own: a cantilever clamped at its root peaks at the
// clamp's edge; a bar with a hole, clamped at one end and pulled at the
// other, peaks at the hole, far from the clamp.
TEST_CASE("a peak on a support's edge is flagged, and one elsewhere is not",
          "[fem][pin][run][slow]") {
  MEMORY_CEILING(0.36, 32000, 60000);
  {
    auto p = MakePlate(80.0, 10.0, 10.0, 0.0, {}, "steel");
    Document& doc = p->doc;
    fem::Study s = NewStudy(doc, "Cantilever");
    s.meshSize = 2.5;
    s.loads.push_back(Support(doc, fem::LoadType::Fixed, p->endX0));
    s.loads.push_back(Force(doc, p->endX1, 500.0, glm::dvec3(0, 0, -1)));
    fem::StudyRuntime rt;
    std::string err;
    REQUIRE_RUN(fem::RunStudy(doc, s, rt, &err));
    const fem::FemResults& r = rt.bodies[0].results;
    REQUIRE(r.supportEdgePeak.flagged);
    CHECK(r.supportEdgePeak.support == s.loads[0].id);
    CHECK(r.supportEdgePeak.awayMPa > 0.0);
    CHECK(r.supportEdgePeak.awayMPa < r.maxVonMises);
    // The fixed support's reaction answers the load.
    const auto* sr = ReactionOf(r, s.loads[0].id);
    REQUIRE(sr);
    CHECK_THAT(sr->forceN.z, WithinRel(500.0, 1e-4));
  }
  {
    auto p = MakePlate(120.0, 20.0, 4.0, 10.0, {60.0}, "steel");
    Document& doc = p->doc;
    fem::Study s = NewStudy(doc, "Bar");
    s.meshSize = 2.0;
    s.loads.push_back(Support(doc, fem::LoadType::Fixed, p->endX0));
    s.loads.push_back(Force(doc, p->endX1, 1000.0, glm::dvec3(1, 0, 0)));
    fem::StudyRuntime rt;
    std::string err;
    REQUIRE_RUN(fem::RunStudy(doc, s, rt, &err));
    const fem::FemResults& r = rt.bodies[0].results;
    INFO("peak at x " << r.maxVmAt.x);
    CHECK(std::abs(r.maxVmAt.x - 60.0) < 6.0);
    CHECK_FALSE(r.supportEdgePeak.flagged);
  }
}
#endif // HAVE_NETGEN

// A pin that leaves a mechanism is refused, naming it -- never factored.
TEST_CASE("a pin is refused where it cannot hold the part",
          "[fem][pin][slow]") {
  MEMORY_CEILING(0.24, 31000, 12000);
  auto p = MakePlate(60.0, 12.0, 5.0, 5.0, {8.0, 30.0}, "pla");
  Document& doc = p->doc;
  fem::StudyRuntime rt;
  std::string err;

  SECTION("on a face that is not a cylinder") {
    fem::Study s = NewStudy(doc, "Flat");
    s.loads.push_back(Support(doc, fem::LoadType::Pin, p->endX0));
    s.loads.push_back(Force(doc, p->endX1, 10.0, glm::dvec3(0, -1, 0)));
    CHECK_FALSE_RUN(fem::RunStudy(doc, s, rt, &err));
    CHECK_THAT(err, ContainsSubstring("cylindrical face"));
  }
#ifdef HAVE_NETGEN // found on the meshed part
  SECTION("alone and free to turn: a lever on one pin is a mechanism") {
    fem::Study s = NewStudy(doc, "One pin");
    s.meshSize = 2.0;
    s.loads.push_back(Support(doc, fem::LoadType::Pin, p->bores[0]));
    s.loads.push_back(Force(doc, p->endX1, 10.0, glm::dvec3(0, -1, 0)));
    CHECK_FALSE_RUN(fem::RunStudy(doc, s, rt, &err));
    CHECK_THAT(err,
               ContainsSubstring("free to turn") &&
                   ContainsSubstring("pin " + std::to_string(s.loads[0].id)) &&
                   ContainsSubstring("fix_rotation"));
    // Held from turning, the same pin carries it.
    s.loads[0].fixRotation = true;
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO(err);
    CHECK(ok);
  }
  SECTION("two pins on one axis still let it turn") {
    auto q = MakePlate(60.0, 12.0, 5.0, 5.0, {8.0}, "pla");
    fem::Study s = NewStudy(q->doc, "Coaxial");
    s.meshSize = 2.0;
    fem::Load half = Support(q->doc, fem::LoadType::Pin, q->bores[0]);
    half.region.kind = fem::LoadRegion::Kind::Band;
    half.region.normal = glm::dvec3(0, 0, 1);
    half.region.fromMm = -1.0;
    half.region.toMm = 2.5;
    fem::Load other = half;
    other.id = q->doc.AllocateId();
    other.region.fromMm = 2.5;
    other.region.toMm = 6.0;
    s.loads.push_back(half);
    s.loads.push_back(other);
    s.loads.push_back(Force(q->doc, q->endX1, 10.0, glm::dvec3(0, -1, 0)));
    CHECK_FALSE_RUN(fem::RunStudy(q->doc, s, rt, &err));
    CHECK_THAT(err, ContainsSubstring("free to turn"));
  }
  SECTION("a load that lifts the part off the halves of its bores") {
    fem::Study s = NewStudy(doc, "Lift");
    s.meshSize = 2.0;
    // Only the lower halves of the two bores: each pin can push the lever
    // down and nothing else, so pushed down at its end, it falls off them.
    for (const ElementRef& bore : p->bores) {
      fem::Load low = Support(doc, fem::LoadType::Pin, bore);
      low.region.kind = fem::LoadRegion::Kind::Band;
      low.region.normal = glm::dvec3(0, 1, 0);
      low.region.fromMm = -1.0;
      low.region.toMm = 5.0; // below the axes (y = 6) by a facet or more
      s.loads.push_back(low);
    }
    s.loads.push_back(Force(doc, p->endX1, 10.0, glm::dvec3(0, -1, 0)));
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO(err);
    CHECK_FALSE(ok);
    CHECK_THAT(err, ContainsSubstring("pull it off its pins"));
  }
#endif // HAVE_NETGEN
  SECTION("on a modal or a topology study") {
    fem::Study s = NewStudy(doc, "Modal");
    s.type = fem::AnalysisType::Modal;
    s.loads.push_back(Support(doc, fem::LoadType::Pin, p->bores[0], true));
    CHECK_FALSE_RUN(fem::RunStudy(doc, s, rt, &err));
    CHECK_THAT(err, ContainsSubstring("modal study's supports are fixed"));
    s.type = fem::AnalysisType::Topology;
    s.loads.push_back(Force(doc, p->endX1, 10.0, glm::dvec3(0, -1, 0)));
    CHECK_FALSE_RUN(fem::RunTopology(doc, s, rt, &err));
    CHECK_THAT(err, ContainsSubstring("topology study's supports are fixed"));
  }
}

#ifdef HAVE_NETGEN
// The iterative solve agrees with the direct one on a pinned part, and an
// external (GPU) solver offered for it declines, saying why: it applies its
// element matrices in x, y, z, and a pin holds its nodes in their own frames.
TEST_CASE("a pinned study solves iteratively as it does directly, and the "
          "GPU says it declined",
          "[fem][pin][run]") {
  MEMORY_CEILING(0.26, 37000, 6500);
  auto p = MakePlate(60.0, 20.0, 4.0, 8.0, {12.0}, "steel");
  Document& doc = p->doc;
  fem::Study s = NewStudy(doc, "Lug");
  s.meshSize = 2.0;
  s.loads.push_back(Support(doc, fem::LoadType::Pin, p->bores[0], true));
  s.loads.push_back(Force(doc, p->endX1, 400.0, glm::dvec3(1, 0, 0)));
  std::string err;
  fem::StudyJobInput in;
  REQUIRE_RUN(fem::PrepareStudy(doc, s, in, &err));
  fem::StudyJobInput again = in;
  fem::StudyRuntime direct, iterative;
  {
    const bool ok = fem::SolvePreparedStudy(in, direct, &err);
    INFO(err);
    REQUIRE(ok);
  }
  fem::SolveOptions opts;
  opts.iterativeAboveDofs = 0;
  bool offered = false;
  opts.makeExternal =
      [&](std::string*) -> std::unique_ptr<fem::TopoLinearSolver> {
    offered = true;
    return nullptr;
  };
  // ...and a running job is told why, not only the result at the end.
  std::vector<std::string> told;
  opts.gpuDeclined = [&](const std::string& why) { told.push_back(why); };
  {
    const bool ok = fem::SolvePreparedStudy(again, iterative, &err, opts);
    INFO(err);
    REQUIRE(ok);
  }
  CHECK_FALSE(offered);
  REQUIRE_FALSE(told.empty());
  CHECK_THAT(told.front(), ContainsSubstring("pin support"));
  CHECK_THAT(iterative.solver, ContainsSubstring("GPU declined") &&
                                   ContainsSubstring("pin support"));
  const auto& u0 = direct.bodies[0].results.displacement;
  const auto& u1 = iterative.bodies[0].results.displacement;
  REQUIRE(u0.size() == u1.size());
  double worst = 0.0;
  for (size_t i = 0; i < u0.size(); ++i)
    worst = std::max(worst, glm::length(u0[i] - u1[i]));
  CHECK(worst < 1e-5 * direct.maxDisplacement);
  CHECK_THAT(iterative.maxVonMises, WithinRel(direct.maxVonMises, 1e-4));
}
#endif // HAVE_NETGEN

#ifdef HAVE_NETGEN
namespace {
// A flanged bushing: a sleeve of diameter `od` and length `len` along +z
// from z = 0, a flange of diameter `fd` and thickness `ft` above it, and a
// bore of diameter `bd` through both.
struct Bushing {
  Document doc;
  ElementRef sleeve, bore;
};
std::unique_ptr<Bushing> MakeBushing(double od, double len, double fd,
                                     double ft, double bd,
                                     const char* material) {
  auto b = std::make_unique<Bushing>();
  Document& doc = b->doc;
  auto sleeve = std::make_unique<CylinderFeature>(
      "Sleeve", glm::dvec3(0), glm::dvec3(0, 0, 1), od / 2, len);
  sleeve->SetMaterial(material);
  doc.AddFeature(std::move(sleeve));
  const uint64_t s = doc.GetFeature(0)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Flange", glm::dvec3(0, 0, len), glm::dvec3(0, 0, 1), fd / 2, ft));
  const uint64_t f = doc.GetFeature(1)->GetId();
  doc.AddFeature(
      std::make_unique<BooleanFeature>("Join", s, f, BooleanOp::Union));
  const uint64_t j = doc.GetFeature(2)->GetId();
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Hole", glm::dvec3(0, 0, -1), glm::dvec3(0, 0, 1), bd / 2, len + ft + 2));
  const uint64_t h = doc.GetFeature(3)->GetId();
  doc.AddFeature(
      std::make_unique<BooleanFeature>("Bore", j, h, BooleanOp::Subtract));
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    REQUIRE(info.has_value());
    if (info->kind != "cylinder")
      continue;
    if (std::abs(info->radius - od / 2) < 1e-6)
      b->sleeve = {body.createdBy, name};
    else if (std::abs(info->radius - bd / 2) < 1e-6)
      b->bore = {body.createdBy, name};
  }
  REQUIRE_FALSE(b->sleeve.name.empty());
  REQUIRE_FALSE(b->bore.name.empty());
  return b;
}
} // namespace

TEST_CASE("a short sleeve on a pin, leaned on off its end, settles on its "
          "two ends",
          "[fem][pin][slow]") {
  MEMORY_CEILING(0.17, 15000, 2600);
  // The woodcutter's left bushing: a 14.8 x 6.2 mm sleeve under a 2 mm
  // flange, on a pin over its sleeve held from turning, loaded through its
  // bore by 35 N 22 mm off the sleeve's middle. The load tilts it, pressing
  // the sleeve at its two ends on opposite sides; the contact set once
  // cycled between them and never settled ("did not settle in 30
  // iterations" at 1.6 mm, and in 131 it ended still pulling).
  constexpr double P = 35.0, off = 22.0;
  for (const double h : {1.6}) {
    auto b = MakeBushing(14.8, 6.2, 20.0, 2.0, 8.0, "pla");
    Document& doc = b->doc;
    fem::Study s = NewStudy(doc, "Bushing");
    s.meshSize = h;
    s.converge = fem::ConvergeMode::Never;
    const fem::Load pin = Support(doc, fem::LoadType::Pin, b->sleeve, true);
    s.loads.push_back(pin);
    fem::Load r;
    r.id = doc.AllocateId();
    r.type = fem::LoadType::Remote;
    r.face = b->bore;
    r.magnitude = P;
    r.direction = glm::dvec3(1, 0, 0);
    r.point = glm::dvec3(0, 0, 3.1 + off);
    r.hasPoint = true;
    s.loads.push_back(r);
    fem::StudyRuntime rt;
    std::string err;
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO("mesh " << h << " mm: " << err);
    REQUIRE(ok);
    const fem::FemResults::SupportReaction* sr =
        ReactionOf(rt.bodies[0].results, pin.id);
    REQUIRE(sr != nullptr);
    std::printf("pin: bushing at %.1f mm, reaction (%.4f, %.4f, %.4f) N, "
                "pressing over %.2f of %.2f mm^2\n",
                h, sr->forceN.x, sr->forceN.y, sr->forceN.z, sr->contactAreaMm2,
                sr->faceAreaMm2);
    // The pin answers the load, and presses on part of the sleeve only.
    CHECK_THAT(sr->forceN.x, WithinRel(-P, 1e-3));
    CHECK(std::abs(sr->forceN.y) < 1e-3 * P);
    CHECK(sr->contactAreaMm2 > 0.0);
    CHECK(sr->contactAreaMm2 < 0.5 * sr->faceAreaMm2);
  }
}

TEST_CASE("a pin pressed in a seat and bent outside it peaks where its "
          "moment does, not where its contact ends",
          "[fem][pin][slow][asan_slow]") {
  MEMORY_CEILING(0.28, 40000, 11000);
  // The woodcutter's handle pin: a round pin held by a pin support over the
  // length of its seat, pushed down along its free length. Bending
  // stretches its surface along the axis; a pin that held every node it
  // pressed on along the axis as well as into it held that stretch where
  // the contact ran, so where the contact ended inside the seat the surface
  // went from stuck to free -- a stress that grew as the mesh refined
  // (21.8 -> 33.5 MPa on the woodcutter's pin, its factor 2.2 -> 1.4;
  // here 8.2 -> 9.9 MPa, 2.5 mm inside the seat) and that no frictionless
  // pin makes. Held along the axis only as a whole, the peak off the
  // seat's rim is the beam's bending where the pin leaves the seat (6.1
  // and 6.5 MPa against the beam's 6.5 and 6.6), and it settles.
  constexpr double r = 3.0, seat = 6.0, len = 20.0, F = 20.0;
  constexpr double from = 8.0; // the load's band: from..len
  Document doc;
  auto cyl = std::make_unique<CylinderFeature>("Pin", glm::dvec3(0),
                                               glm::dvec3(1, 0, 0), r, len);
  cyl->SetMaterial("pla");
  doc.AddFeature(std::move(cyl));
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];
  ElementRef shank;
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    REQUIRE(info.has_value());
    if (info->kind == "cylinder")
      shank = {body.createdBy, name};
  }
  REQUIRE_FALSE(shank.name.empty());
  const auto band = [](double a, double b) {
    fem::LoadRegion g;
    g.kind = fem::LoadRegion::Kind::Band;
    g.normal = glm::dvec3(1, 0, 0);
    g.fromMm = a;
    g.toMm = b;
    return g;
  };
  // M c / I of the push about x, on the pin's round section.
  const double arm = 0.5 * (from + len);
  const auto beam = [&](double x) {
    return F * (arm - x) * r / (std::numbers::pi * std::pow(r, 4) / 4.0);
  };
  std::vector<double> away;
  for (const double h : {1.0, 0.75}) {
    fem::Study s = NewStudy(doc, "Pin");
    s.meshSize = h;
    s.converge = fem::ConvergeMode::Never;
    fem::Load pin = Support(doc, fem::LoadType::Pin, shank, true);
    pin.region = band(0.0, seat);
    s.loads.push_back(pin);
    fem::Load push = Force(doc, shank, F, glm::dvec3(0, 0, -1));
    push.region = band(from, len);
    s.loads.push_back(push);
    fem::StudyRuntime rt;
    std::string err;
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO("mesh " << h << " mm: " << err);
    REQUIRE(ok);
    const fem::FemResults& res = rt.bodies[0].results;
    const auto& e = res.supportEdgePeak;
    std::printf("pin in a seat at %.2f mm: headline %.2f MPa; away %.2f MPa "
                "at x %.2f (the beam there %.2f)\n",
                h, res.maxVonMises, e.awayMPa, e.awayAt.x, beam(e.awayAt.x));
    // The seat's rim is the singular edge; off it, the peak is the pin's
    // bending on its free length, as the beam reads it there.
    REQUIRE(e.flagged);
    CHECK(e.awayAt.x > seat);
    CHECK_THAT(e.awayMPa, WithinRel(beam(e.awayAt.x), 0.15));
    // The pin answers the push, and holds it along the axis as a whole.
    const fem::FemResults::SupportReaction* sr = ReactionOf(res, pin.id);
    REQUIRE(sr != nullptr);
    CHECK_THAT(sr->forceN.z, WithinRel(F, 1e-3));
    CHECK(std::abs(sr->forceN.x) < 1e-3 * F);
    away.push_back(e.awayMPa);
  }
  // And it settles: a finer mesh moves it a few percent, not half again.
  REQUIRE(away.size() == 2);
  CHECK_THAT(away[1], WithinRel(away[0], 0.1));
}
#endif

#ifdef HAVE_NETGEN
// The same through a study: a lug on one pin held from turning, and the same
// lug with that pin given twice -- two pins on one face, every node in both
// ties. Each tie's master is a slave of the other's; the answer is the one
// pin's.
TEST_CASE("two pins held from turning on one bore answer as one",
          "[fem][pin][run]") {
  MEMORY_CEILING(0.17, 15000, 2400);
  auto p = MakePlate(40.0, 12.0, 4.0, 5.0, {8.0}, "pla");
  Document& doc = p->doc;
  const auto solve = [&](int pins, fem::StudyRuntime& rt) {
    fem::Study s = NewStudy(doc, pins == 1 ? "One" : "Two");
    s.meshSize = 2.0;
    s.converge = fem::ConvergeMode::Never;
    for (int k = 0; k < pins; ++k)
      s.loads.push_back(Support(doc, fem::LoadType::Pin, p->bores[0], true));
    s.loads.push_back(Force(doc, p->endX1, 10.0, glm::dvec3(0, -1, 0)));
    std::string err;
    const bool ok = fem::RunStudy(doc, s, rt, &err);
    INFO(err);
    REQUIRE(ok);
  };
  fem::StudyRuntime one, two;
  solve(1, one);
  solve(2, two);
  const fem::FemResults& a = one.bodies[0].results;
  const fem::FemResults& b = two.bodies[0].results;
  REQUIRE(a.maxDisplacement > 0.0);
  CHECK_THAT(b.maxDisplacement, WithinRel(a.maxDisplacement, 1e-6));
  CHECK_THAT(b.maxVonMises, WithinRel(a.maxVonMises, 1e-6));
}

// A node is held in one frame. Two pins whose faces meet but whose axes do
// not -- a bore crossed by a smaller cross-bore -- would read the second
// pin's holds in the first's frame at the nodes they share; that is refused,
// naming both, rather than solved wrong.
TEST_CASE("pins whose faces meet off one axis are refused", "[fem][pin]") {
  MEMORY_CEILING(0.13, 0, 15000);
  Document doc;
  auto box =
      std::make_unique<BoxFeature>("Block", glm::dvec3(0), 40.0, 40.0, 20.0);
  box->SetMaterial("pla");
  doc.AddFeature(std::move(box));
  uint64_t solid = doc.GetFeature(0)->GetId();
  const auto drill = [&](const glm::dvec3& at, const glm::dvec3& dir, double r,
                         double len) {
    doc.AddFeature(std::make_unique<CylinderFeature>("Hole", at, dir, r, len));
    const uint64_t tool = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
    doc.AddFeature(std::make_unique<BooleanFeature>("Bore", solid, tool,
                                                    BooleanOp::Subtract));
    solid = doc.GetFeature(doc.FeatureCount() - 1)->GetId();
  };
  drill(glm::dvec3(20, 20, -1), glm::dvec3(0, 0, 1), 5.0, 22.0);
  drill(glm::dvec3(20, -1, 10), glm::dvec3(0, 1, 0), 3.0, 42.0);
  REQUIRE(doc.GetBodies().size() == 1);
  const Body& body = doc.GetBodies()[0];
  ElementRef vertical, cross, end;
  for (const auto& [index, name] : body.elementMap.names) {
    const auto info = Measure::DescribeFaceAt(body, index);
    REQUIRE(info.has_value());
    const ElementRef ref{body.createdBy, name};
    if (info->kind == "cylinder")
      (std::abs(info->axis.z) > 0.9 ? vertical : cross) = ref;
    else if (std::abs(info->centroid.x - 40.0) < 1e-6)
      end = ref;
  }
  REQUIRE_FALSE(vertical.name.empty());
  REQUIRE_FALSE(cross.name.empty());
  REQUIRE_FALSE(end.name.empty());
  fem::Study s = NewStudy(doc, "Crossed");
  s.meshSize = 3.0;
  s.converge = fem::ConvergeMode::Never;
  s.loads.push_back(Support(doc, fem::LoadType::Pin, vertical, true));
  s.loads.push_back(Support(doc, fem::LoadType::Pin, cross, true));
  s.loads.push_back(Force(doc, end, 10.0, glm::dvec3(0, -1, 0)));
  fem::StudyRuntime rt;
  std::string err;
  CHECK_FALSE_RUN(fem::RunStudy(doc, s, rt, &err));
  CHECK_THAT(err, ContainsSubstring("share nodes"));
  CHECK_THAT(err, ContainsSubstring(std::to_string(s.loads[0].id)));
  CHECK_THAT(err, ContainsSubstring(std::to_string(s.loads[1].id)));
}
#endif

#ifdef HAVE_FEM_SOLVER
// Two ties that share a DOF -- the seam nodes of a bore split into two faces,
// each face pinned and held from turning. The shared DOF is a slave of the
// first tie and the largest term of the second, and the first tie's master
// is a term of the second too: each tie must still hold in the answer, not
// lose a term or read a DOF the reduction removed (an index of -1).
TEST_CASE("two ties that share their DOF both hold", "[fem][pin]") {
  MEMORY_CEILING(0.14, 3000, 480);
  const double L = 40.0, W = 4.0;
  const fem::FemMesh mesh = GenerateBoxMesh(10, 2, 2, L, W, W);
  fem::Supports sup;
  std::vector<int> atA, atB; // the nodes of two sections, x = 20 and x = 30
  for (int n = 0; n < (int)mesh.nodes.size(); ++n) {
    const double x = mesh.nodes[n].x;
    if (std::abs(x) < 1e-9)
      sup.fixedNodes.push_back(n);
    else if (std::abs(x - 20.0) < 1e-9)
      atA.push_back(n);
    else if (std::abs(x - 30.0) < 1e-9)
      atB.push_back(n);
  }
  REQUIRE(atA.size() > 3);
  REQUIRE(atB.size() > 3);
  // Tie A: sum u_y over section A, its first node weighted twice (its
  // master). Tie B: sum u_y over section B, plus A's master, plus A's second
  // node weighted ten times (B's master, and a slave of A).
  fem::Tie a, b;
  for (size_t i = 0; i < atA.size(); ++i)
    a.entries.push_back({atA[i], 1, i == 0 ? 2.0 : 1.0});
  for (int n : atB)
    b.entries.push_back({n, 1, 1.0});
  b.entries.push_back({atA[0], 1, 1.0});
  b.entries.push_back({atA[1], 1, 10.0});
  for (const auto* nodes : {&atA, &atB})
    for (int n : *nodes) {
      fem::HeldNode h;
      h.node = n;
      sup.held.push_back(h);
    }
  sup.ties = {a, b};
  // Pulled sideways (y) at the free end.
  fem::FaceLoad pull;
  pull.type = fem::LoadType::Force;
  pull.magnitude = 100.0;
  pull.direction = glm::dvec3(0, 1, 0);
  for (int t = 0; t < (int)mesh.boundary.size(); ++t)
    if (mesh.boundary[t].faceIndex == 1)
      pull.tris.push_back(t);
  std::string err;
  const auto r = fem::SolveCases(mesh, {fem::Material{200000.0, 0.3}}, sup,
                                 {{pull}}, &err);
  INFO(err);
  REQUIRE(r.has_value());
  const fem::FemResults& res = r->front();
  for (const fem::Tie* tie : {&a, &b}) {
    double sum = 0.0, size = 0.0;
    for (const fem::Tie::Entry& e : tie->entries) {
      sum += e.coef * res.displacement[e.node].y;
      size += std::abs(e.coef * res.displacement[e.node].y);
    }
    INFO("tie " << (tie == &a ? "A" : "B") << ": sum " << sum << " of "
                << size);
    REQUIRE(size > 0.0);
    CHECK(std::abs(sum) < 1e-9 * size);
  }
  // The end still moves the way it is pulled: the ties hold two sections
  // from sliding as a whole, not the beam.
  CHECK(res.maxDisplacement > 0.0);
}

// The reduced stiffness is built in place -- a pattern from the mesh's node
// adjacency, the element matrices summed into it column block by column
// block -- rather than from 900 triplets an element
// (docs/simulation/README.md#the-stiffness-assembly). Each entry is summed
// in element order, as setFromTriplets summed them, so it is the triplets'
// matrix to the bit: here with nodes held in turned frames, a prescribed
// direction, two ties sharing a DOF, and the lower triangle the modal and
// buckling solves build. And K x applied element by element, never
// assembled (a GPU solve's residual), is K x.
TEST_CASE("the stiffness assembled in place is the triplets' to the bit",
          "[fem][solver]") {
  const fem::FemMesh mesh = GenerateBoxMesh(8, 3, 2, 40.0, 6.0, 4.0);
  fem::Supports sup;
  std::vector<int> atA, atB, atC;
  for (int n = 0; n < (int)mesh.nodes.size(); ++n) {
    const double x = mesh.nodes[n].x;
    if (std::abs(x) < 1e-9)
      sup.fixedNodes.push_back(n);
    else if (std::abs(x - 15.0) < 1e-9)
      atC.push_back(n);
    else if (std::abs(x - 20.0) < 1e-9)
      atA.push_back(n);
    else if (std::abs(x - 30.0) < 1e-9)
      atB.push_back(n);
  }
  REQUIRE(atA.size() > 3);
  REQUIRE(atB.size() > 3);
  REQUIRE(atC.size() > 3);
  const double c = std::cos(0.5), s = std::sin(0.5);
  const std::array<glm::dvec3, 3> turned{
      glm::dvec3(1, 0, 0), glm::dvec3(0, c, s), glm::dvec3(0, -s, c)};
  for (int n : atC) { // held along a turned direction, moved 0.01 mm
    fem::HeldNode h;
    h.node = n;
    h.frame = turned;
    h.held = {false, true, false};
    h.value = {0.0, 0.01, 0.0};
    sup.held.push_back(h);
  }
  fem::Tie a, b;
  for (size_t i = 0; i < atA.size(); ++i)
    a.entries.push_back({atA[i], 1, i == 0 ? 2.0 : 1.0});
  for (int n : atB)
    b.entries.push_back({n, 1, 1.0});
  b.entries.push_back({atA[0], 1, 1.0});
  b.entries.push_back({atA[1], 1, 10.0});
  for (const auto* nodes : {&atA, &atB})
    for (int n : *nodes) {
      fem::HeldNode h;
      h.node = n;
      h.frame = turned;
      sup.held.push_back(h);
    }
  sup.ties = {a, b};
  const fem::Material steel{200000.0, 0.3};
  for (const fem::Supports& held : {fem::Supports{{0, 1, 2}}, sup})
    for (const bool lowerOnly : {false, true}) {
      INFO((held.ties.empty() ? "fixed only" : "frames and ties")
           << (lowerOnly ? ", lower triangle" : ", whole"));
      const auto builds = fem::internal::BuildReducedStiffnessForTest(
          mesh, steel, held, lowerOnly);
      REQUIRE(builds.has_value());
      Eigen::SparseMatrix<double> want = builds->fromTriplets;
      want.makeCompressed();
      const Eigen::SparseMatrix<double>& got = builds->inPlace;
      REQUIRE(got.rows() == want.rows());
      REQUIRE(got.nonZeros() == want.nonZeros());
      size_t differ = 0;
      for (Eigen::Index k = 0; k <= want.cols(); ++k)
        differ += got.outerIndexPtr()[k] != want.outerIndexPtr()[k];
      for (Eigen::Index k = 0; k < want.nonZeros(); ++k)
        differ += got.innerIndexPtr()[k] != want.innerIndexPtr()[k] ||
                  got.valuePtr()[k] != want.valuePtr()[k];
      CHECK(differ == 0);
      if (!lowerOnly) {
        const Eigen::VectorXd Kx = want * builds->x;
        CHECK((builds->applied - Kx).norm() <= 1e-12 * Kx.norm());
      }
    }
}
#endif // HAVE_FEM_SOLVER

#ifdef HAVE_NETGEN
// The lug the pin test hangs, loaded the other way: clamped at its far end
// and pulled by a bearing load on its bore (docs/simulation/README.md
// #bearing-loads), the load a pin in the hole puts there. The clamp answers
// the force, and the bore's radial stress where it is pushed straight is
// the cosine distribution's peak pressure (4/pi) F/(dt) -- the number the
// pin test reads its bearing stress against -- with nothing on the far
// half.
TEST_CASE("a lug under a bearing load bears (4/pi) F/(dt) on its bore",
          "[fem][pin][bearing][run]") {
  MEMORY_CEILING(0.077, 0, 9700);
  const double L = 60.0, w = 20.0, t = 4.0, d = 8.0, x0 = 12.0, F = 400.0;
  auto p = MakePlate(L, w, t, d, {x0}, "steel");
  Document& doc = p->doc;
  fem::Study s = NewStudy(doc, "Lug on a bearing load");
  s.meshSize = 1.6;
  s.converge = fem::ConvergeMode::Never;
  s.loads.push_back(Support(doc, fem::LoadType::Fixed, p->endX1));
  fem::Load b;
  b.id = doc.AllocateId();
  b.type = fem::LoadType::Bearing;
  b.face = p->bores[0];
  b.magnitude = F;
  b.direction = glm::dvec3(-1, 0, 0); // towards the lug's end
  s.loads.push_back(b);
  const uint64_t clampId = s.loads[0].id;
  fem::StudyRuntime rt;
  std::string err;
  const bool ok = fem::RunStudy(doc, s, rt, &err);
  INFO(err);
  REQUIRE(ok);
  const fem::StudyBodyResult& body = rt.bodies[0];
  const fem::FemResults& r = body.results;
  const auto* sr = ReactionOf(r, clampId);
  REQUIRE(sr);
  CHECK_THAT(sr->forceN.x, WithinRel(F, 1e-6));
  CHECK_THAT(sr->forceN.y, WithinAbs(0.0, 1e-6 * F));
  CHECK_THAT(sr->forceN.z, WithinAbs(0.0, 1e-6 * F));
  // No moment about the bore's axis (z through the hole): the clamp's
  // moment about it is the force's lever arm only, which is zero, the
  // force passing through the axis.
  const glm::dvec3 axisO(x0, w / 2, t / 2);
  const glm::dvec3 aboutAxis =
      sr->momentNmm - glm::cross(axisO, sr->forceN); // moved to the axis
  INFO("clamp moment about the axis " << aboutAxis.z << " N mm");
  CHECK(std::abs(aboutAxis.z) < 1e-3 * F * d);

  double peak = 0.0, far = 0.0;
  for (size_t n = 0; n < body.mesh.nodes.size(); ++n) {
    const glm::dvec3 x = body.mesh.nodes[n];
    glm::dvec3 rv = x - glm::dvec3(x0, w / 2, 0.0);
    rv.z = 0.0;
    const double rr = glm::length(rv);
    if (std::abs(rr - d / 2) > 1e-3 || x.z < 0.5 || x.z > t - 0.5)
      continue;
    const glm::dvec3 m = rv / rr;
    const double sigRR = fem::NormalStress(r.stress[n], m);
    if (m.x < -0.97)
      peak = std::max(peak, -sigRR);
    if (m.x > 0.7)
      far = std::max(far, std::abs(sigRR));
  }
  const double p0 = 4.0 / std::numbers::pi * F / (d * t);
  INFO("bore peak " << peak << " MPa against (4/pi) F/(dt) " << p0
                    << "; far side " << far);
  CHECK_THAT(peak, WithinRel(p0, 0.10));
  CHECK(far < 0.15 * peak);
}
#endif // HAVE_NETGEN
