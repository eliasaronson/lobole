// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Assemblies a bearing or a retaining ring is fitted in, shared by
// test_bearings.cpp, test_retaining_rings.cpp and test_answer_readback.cpp.
#include <catch2/catch_test_macros.hpp>

#include "core/Document.h"
#include "core/Feature.h"
#include "core/Measure.h"
#include "core/PrintAllowance.h"
#include "core/features/BooleanFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/RetainingRingGrooveFeature.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/DocumentSlots.h"

#include <cmath>
#include <memory>
#include <numbers>

namespace bearing_fixtures {

struct Rig {
  ui::AppState state;
  size_t shaftTab = 0;
  uint64_t shaftOcc = 0;
  ElementRef journal; // the Ø10 cylinder
  ElementRef rim;     // where it meets the shoulder
  uint64_t shaftFeature = 0;
};

// A stepped shaft: a Ø20 x 10 collar at z 0..10 and a Ø10 x 40 journal on
// it (other radii when given), optionally with a fillet of `fillet` where
// they meet. Placed once in an assembly "Rig", which is left active.
inline void BuildRig(Rig& rig, double fillet = 0.0, double collarRadius = 10.0,
                     double journalRadius = 5.0) {
  ui::AppState& state = rig.state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  rig.shaftTab = ui::AddPart(state, "Shaft");
  ui::SetActivePart(state, rig.shaftTab);
  Document& doc = *state.document;
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Collar", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), collarRadius, 10.0));
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Journal", glm::dvec3(0, 0, 10), glm::dvec3(0, 0, 1), journalRadius,
      40.0));
  doc.AddFeature(std::make_unique<BooleanFeature>(
      "Join", doc.GetFeature(0)->GetId(), doc.GetFeature(1)->GetId(),
      BooleanOp::Union));
  REQUIRE(doc.Regenerate());
  const auto findRim = [&]() {
    const Body& body = doc.GetBodies().front();
    for (const auto& [index, mapped] : body.elementMap.edgeNames) {
      const auto edge = Measure::DescribeEdgeAt(body, index);
      if (edge && edge->kind == "circle" &&
          std::abs(edge->radius - journalRadius) < 1e-6 &&
          std::abs(edge->midpoint.z - 10.0) < 1e-6)
        return ElementRef{body.createdBy, mapped};
    }
    return ElementRef{};
  };
  if (fillet > 0.0) {
    const ElementRef edge = findRim();
    REQUIRE(edge.IsSet());
    doc.AddFeature(std::make_unique<FilletFeature>(
        "Fillet", std::vector<ElementRef>{edge}, fillet));
    REQUIRE(doc.Regenerate());
  }
  const Body& body = doc.GetBodies().front();
  rig.shaftFeature = body.createdBy;
  for (const auto& [index, mapped] : body.elementMap.names) {
    const auto face = Measure::DescribeFaceAt(body, index);
    if (face && face->kind == "cylinder" &&
        std::abs(face->radius - journalRadius) < 1e-6)
      rig.journal = ElementRef{body.createdBy, mapped};
  }
  REQUIRE(rig.journal.IsSet());
  if (fillet == 0.0) {
    rig.rim = findRim();
    REQUIRE(rig.rim.IsSet());
  }
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = state.parts[rig.shaftTab].id;
  occ.name = "Shaft";
  rig.shaftOcc = state.assembly->AddOccurrence(occ);
}

// A Ø`d` x 40 rod on z 0..40 in its own part tab, a DIN 471 groove cut from
// its bottom rim at `offset`, placed in an assembly "Rig" off the origin and
// turned a quarter about X, so nothing reads in the part's own frame by
// accident.
struct GroovedRod {
  ui::AppState state;
  size_t tab = 0;
  uint64_t partId = 0;
  uint64_t occ = 0;
  uint64_t body = 0;
  uint64_t grooveId = 0;
  ElementRef floor;
  glm::dmat4 world{1.0};
};

inline void BuildGroovedRod(GroovedRod& r, double offset, bool printed = false,
                            double d = 25.0) {
  ui::AppState& state = r.state;
  state.document = std::make_unique<Document>();
  state.commands = std::make_unique<CommandStack>();
  ui::EnsureParts(state);
  r.tab = ui::AddPart(state, "Rod");
  ui::SetActivePart(state, r.tab);
  Document& doc = *state.document;
  if (printed)
    doc.SetPrintProcess(printfit::Process{"fdm", "petg"});
  doc.AddFeature(std::make_unique<CylinderFeature>(
      "Rod", glm::dvec3(0, 0, 0), glm::dvec3(0, 0, 1), d / 2.0, 40.0));
  REQUIRE(doc.Regenerate());
  const Body& body = doc.GetBodies().front();
  r.body = body.createdBy;
  ElementRef face, rim;
  for (const auto& [index, mapped] : body.elementMap.names) {
    const auto f = Measure::DescribeFaceAt(body, index);
    if (f && f->kind == "cylinder")
      face = ElementRef{r.body, mapped};
  }
  for (const auto& [index, mapped] : body.elementMap.edgeNames) {
    const auto e = Measure::DescribeEdgeAt(body, index);
    if (e && e->kind == "circle" && std::abs(e->midpoint.z) < 1e-6)
      rim = ElementRef{r.body, mapped};
  }
  REQUIRE(face.IsSet());
  REQUIRE(rim.IsSet());
  doc.AddFeature(std::make_unique<RetainingRingGrooveFeature>("Groove", face,
                                                              rim, offset));
  REQUIRE(doc.Regenerate());
  INFO(doc.GetFeature(1)->GetError());
  REQUIRE(doc.GetFeature(1)->GetError().empty());
  const Body& cut = doc.GetBodies().front();
  r.grooveId = doc.GetFeature(1)->GetId();
  for (const RingGrip& g : cut.ringGrips)
    if (g.groove)
      r.floor = g.face;
  REQUIRE(r.floor.IsSet());
  r.partId = state.parts[r.tab].id;
  ui::SetActivePart(state, ui::AddAssembly(state, "Rig"));
  Occurrence occ;
  occ.partId = r.partId;
  occ.name = "Rod";
  occ.position = glm::dvec3(5.0, -3.0, 2.0);
  occ.orientation =
      glm::angleAxis(std::numbers::pi / 2.0, glm::dvec3(1.0, 0.0, 0.0));
  r.occ = state.assembly->AddOccurrence(occ);
  r.world = ui::OccurrenceMatrix(*state.assembly->FindById(r.occ));
}

} // namespace bearing_fixtures
