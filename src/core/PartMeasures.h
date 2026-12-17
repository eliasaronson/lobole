// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/MeasureRadius.h"

// The part-only measures a requirement reads -- a part's mass and volume,
// the area a plane cuts through it -- on a `const Document&`, so the RPCs
// (mass_properties, section), a requirement's check and a design sweep's
// point (core/DesignSweep.h), which measures a copy of the part on a worker,
// call the same function and agree by construction.

#include "core/Document.h"
#include "core/MassProps.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace partmeasure {

// A part's bodies named by the caller: each entry a body NAME or the id of
// the feature that created a body (its `created_by`), answered as the set of
// creating-feature ids. Ids, not body indices, so the choice outlives a
// regeneration that reorders bodies. A feature that created several bodies
// names them all. An entry matching no body is refused naming the bodies
// that exist -- a section or a sheet that silently left one out would look
// right and be wrong. `what` is the parameter's name, for the message.
std::set<uint64_t> ResolveBodies(const Document& doc,
                                 const nlohmann::json& list, const char* what);

// Measure::MassOfBodies over `bodies`, refused as mass_properties refuses:
// a computation that failed, no bodies, or only reference bodies.
// `laidUp` weighs those bodies as laid up (Measure::LaidUp).
// `share` is the part's mass to share among them (Measure::PartShareOf).
Measure::DocumentMass MassOf(const std::vector<Body>& bodies,
                             const Measure::LaidUpBodies* laidUp = nullptr,
                             const Measure::PartShare* share = nullptr);
// The same over a whole part, its part mass included: what a requirement
// and a sweep's point read.
Measure::DocumentMass MassOf(const Document& part,
                             const Measure::LaidUpBodies* laidUp = nullptr);

// The area a plane cuts through `bodies`, and -- `enclosed` -- the area the
// cut material RINGS (docs/inspect/README.md#enclosed-area), with a note
// when material is cut but rings nothing. Throws when the plane cuts no
// body.
//
// `open` names the bodies the plane cuts whose surfaces or triangles do not
// close there, B-Rep and mesh: they bound no material, so no area counts
// them, and `openNote` says so. Without another body cut there is no area at
// all, which is not an area of 0.
struct Section {
  std::optional<double> area;
  std::vector<std::string> openBodies, openMeshes;
  std::string openNote;
  std::optional<double> enclosed;
  std::string enclosedNote;
};
Section SectionOf(const std::vector<Body>& bodies, const glm::dvec3& origin,
                  const glm::dvec3& normal, bool enclosed);

// A section_area requirement's measure ({of, base_plane + offset, or origin
// + normal, bodies?}) on a part: what MeasureSectionArea and a sweep's point
// read. `value` is the area the measure asks for (material or enclosed);
// `detail` what a reader needs beside it. Throws where the plane cuts a body
// that does not close, naming it: what is left over is not the part's area.
struct SectionReading {
  double value = 0.0;
  nlohmann::json detail = nlohmann::json::object();
};
SectionReading SectionAreaMeasure(const Document& doc,
                                  const nlohmann::json& measure);

// How many bodies a part has, reference bodies (a Derived ghost) not
// counted: what a body_count requirement and a batch's `expect` read.
size_t BodyCount(const Document& doc);

// The size along x, y and z of the part's measured box -- the tight box the
// digest reports per body (BodyBounds), over every body that is not a
// reference -- what a bbox requirement and a batch's `expect` read. Throws
// when the part has no such body.
glm::dvec3 BoxSize(const Document& doc);

// A min_radius requirement's measure ({bodies?, facing?, within_deg?}) on a
// part (docs/inspect/README.md#edge-radius): the least convex radius of its
// bodies' surface, mm, 0 at a sharp edge, Measure::MinConvexRadius; what
// the min_radius RPC, the requirement and a sweep's point read. Nothing
// convex facing the way asked reads the largest number there is, with
// `detail.none`: no edge there is too sharp. Throws on a malformed facing
// or within_deg, naming what is accepted, and when there is no face.
struct RadiusReading {
  double value = 0.0;
  nlohmann::json detail = nlohmann::json::object();
};
// `covers`: the fasteners an assembly seats on the part, per placement
// (ui::FastenerCoversOn); the edges they cover are left out and counted in
// detail.covered_edges.
RadiusReading MinRadius(
    const Document& doc, const nlohmann::json& measure,
    const std::vector<std::vector<Measure::RadiusCover>>* covers = nullptr);

// The filter of a min_radius measure: `facing` [x, y, z] or `away_from`
// {origin_mm, direction?} (a point, or the axis through it), exactly one,
// with `within_deg`, or none of the three. Throws naming what is accepted;
// what the requirement checks when it is added and loaded.
Measure::RadiusQuery RadiusQueryFrom(const nlohmann::json& measure);

} // namespace partmeasure
