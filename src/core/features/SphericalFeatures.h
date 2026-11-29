// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"

#include <string>

class Document;

// What swivels, as generated standard parts
// (docs/parts/README.md#spherical-plain-bearings-and-rod-ends). A swivel is
// TWO pieces — the ball (an inner ring) and what holds it — so each is its
// own generated part, placed as its own occurrence and joined by a ball
// mate whose cone is the catalogue's tilt angle. One solid could not
// swivel: a pin through its bore would clash the moment the housing tilted.
//
// Every piece is built with the sphere's centre on the origin and the bore
// axis on +Z; a rod end's shank runs along +X. The designation is the whole
// specification (core/parts/SphericalTable), steel unless told otherwise.

// The outer ring of a radial spherical plain bearing (ISO 12240-1 series E):
// width C, outside D, a spherical inside of the ball's diameter dk.
class SphericalBearingFeature : public Feature {
public:
  SphericalBearingFeature(const std::string& name, std::string designation);
  std::string TypeName() const override { return "SphericalBearing"; }
  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SphericalBearingFeature>(*this);
  }
  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SphericalBearingFeature>(executed);
  }
  bool StampsOwnMaterial() const override { return true; }
  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor&) const override {}

  std::string designation; // "GE 12 E"
};

// A rod end's housing: the eye (width C1, outside d2) holding the ball's
// sphere, and the shank along +X to its end face at x = h — a male thread
// over its last l1, or a female thread l3 deep into it. The thread is
// stamped as a ThreadRegion of its hand, so it engages a tapped hole or a
// stud of the same thread and hand and clashes with any other.
class RodEndFeature : public Feature {
public:
  RodEndFeature(const std::string& name, std::string designation);
  std::string TypeName() const override { return "RodEnd"; }
  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<RodEndFeature>(*this);
  }
  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<RodEndFeature>(executed);
  }
  bool StampsOwnMaterial() const override { return true; }
  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor&) const override {}

  std::string designation; // "SIKAC 8 M", "SALKAC 10 M", "SI 12 E"
};

// The ball: the inner ring of either, a sphere of dk cut to width B with
// the bore d through it. Named by the designation of the bearing or rod end
// it belongs to — it is bought with it, so the BOM folds it into that row.
class SphericalInnerRingFeature : public Feature {
public:
  SphericalInnerRingFeature(const std::string& name, std::string designation);
  std::string TypeName() const override { return "SphericalInnerRing"; }
  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SphericalInnerRingFeature>(*this);
  }
  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SphericalInnerRingFeature>(executed);
  }
  bool StampsOwnMaterial() const override { return true; }
  bool Execute(RegenContext& ctx) override;
  void VisitFeatureRefs(const RefVisitor&) const override {}

  std::string designation; // the bearing's or rod end's
};

// The faces a mate or a fit names, as the suffix of the element name.
namespace swivel {
inline constexpr const char* kBore = "bore";          // inner ring
inline constexpr const char* kSphere = "sphere";      // ball, or its seat
inline constexpr const char* kOutside = "outside";    // outer ring, eye
inline constexpr const char* kSideA = "side_a";       // z < 0
inline constexpr const char* kSideB = "side_b";       // z > 0
inline constexpr const char* kThread = "thread";      // a rod end's thread
inline constexpr const char* kShankEnd = "shank_end"; // its end face, x = h
// "<id>/<role>".
[[nodiscard]] std::string FaceName(const Feature& f, const char* role);
// The role a name carries ("" when none).
[[nodiscard]] std::string RoleOf(const std::string& elementName);
// Drawn clearance between the ball and its seat, mm, on the radius. The
// catalogue gives none (a lined rod end has none); it keeps two coincident
// spheres out of every boolean a contact check runs, which a tilted ball
// would otherwise hand OCC as one surface in two parametrisations.
inline constexpr double kBallClearance = 0.01;
} // namespace swivel

// The one such feature a generated part is made of, or null.
[[nodiscard]] const SphericalBearingFeature*
SoleSphericalBearingOf(const Document* doc);
[[nodiscard]] const RodEndFeature* SoleRodEndOf(const Document* doc);
[[nodiscard]] const SphericalInnerRingFeature*
SoleInnerRingOf(const Document* doc);
