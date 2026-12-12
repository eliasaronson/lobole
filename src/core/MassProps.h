// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"

#include <glm/glm.hpp>

#include <map>
#include <optional>
#include <string>
#include <vector>

class Document;

// Mass properties over a body list (inspection I2), shared by the
// mass_properties RPC and the assembly BOM (A4). Mass assumes model units are
// millimetres: grams = density[kg/m^3] * volume[mm^3] * 1e-6. A body without
// an assigned material (or one whose material has no density) reports its
// mass as unknown, and taints every total it contributes to.
namespace Measure {

struct BodyMass {
  std::string name;
  std::string material; // slug; may be empty
  double volume = 0.0;  // mm^3
  double surfaceArea = 0.0;
  glm::dvec3 centerOfMass{0.0};
  // The VOLUME's second moment (mm^5, i.e. unit density), about the CoM,
  // world axes: what mass_properties reports as `inertia`.
  double inertia[3][3] = {};
  // How far the volume (mm^3) and the area (mm^2) can be off, and the faces
  // (explorer order) whose second estimate did not settle: zero and empty on
  // a body with no face in doubt, and on a mesh body
  // (docs/inspect/README.md#the-face-by-face-integrator).
  double volumeUncertainty = 0.0;
  double areaUncertainty = 0.0;
  std::vector<int> unconvergedFaces;
  // kg/m^3; 0 = unknown. The EFFECTIVE one: the material's, or the body's
  // mass override's (a mass_g's is mass / volume).
  double density = 0.0;
  // Where the mass came from: "material", "density_override" (the body's
  // MassOverride::densityKgM3), "mass_override" (its massG) or "laid_up" (a
  // simulation's shells lay it up: LaidUp). An override wins over the
  // material, an occurrence's included; a laid-up mass wins over the
  // material and a density override, never over a mass_g override.
  // "part_mass": its share by volume of the part's mass (PartMass).
  std::string massSource = "material";
  // A declared mass's basis (an override's, the part mass's): Unset for a
  // material or a laid-up mass, and for a declared one that gives none.
  MassBasis basis = MassBasis::Unset;
  // A laid-up body's: the simulation that lays it up, and what its solid
  // would weigh of its material (0 when the material has no density).
  std::string laidUpIn;
  double solidMassG = 0.0;
  bool massKnown = false;
  double massG = 0.0; // valid when massKnown
  // The MASS's: `inertia` x density, g mm^2, about the CoM, world axes;
  // valid when massKnown (glm, column-major: inertiaGmm2[col][row]).
  glm::dmat3 inertiaGmm2{0.0};
};

struct DocumentMass {
  std::vector<BodyMass> bodies;
  double volume = 0.0;
  // Mass-weighted when massKnown; else the VOLUME centroid, which is the
  // centre of mass only if the bodies share one density.
  glm::dvec3 centerOfMass{0.0};
  bool massKnown = true; // false when any body's density is unknown
  double massG = 0.0;
  // The bodies whose mass is an override (BodyMass::massSource not
  // "material"), by name: what every total that sums them names.
  std::vector<std::string> overridden;
  // The bodies weighed as laid up (massSource "laid_up"), by name.
  std::vector<std::string> laidUp;
  // Every body's mass inertia carried to `centerOfMass` (parallel axis),
  // g mm^2, world axes; valid when massKnown.
  glm::dmat3 inertiaGmm2{0.0};
  // Grams by where they came from (mass_properties `by_source`): "material",
  // "laid_up", and a declared mass by its basis ("measured", "datasheet",
  // "estimate", "unset"); empty unless massKnown. Sums to massG.
  std::map<std::string, double> bySource;
};

// A part's mass to share among its bodies (PartMass, resolved: a stated
// mass, or its source's catalogue mass) and its basis.
struct PartShare {
  double massG = 0.0;
  MassBasis basis = MassBasis::Unset;
};

// Unit-density OCC mass properties x material density for every body --
// `materialOverride`'s density for all of them when it is set (an
// occurrence made of another material than its part). nullopt (with `error`
// set) when a shape's computation fails.
// The density `body`'s mass override gives it, kg/m^3: its density_kg_m3,
// or its mass_g over `volumeMm3` (the body's own volume, computed when
// negative). nullopt when it has none -- the material's density stands.
// What a study weighs a body's elements by (docs/inspect/README.md
// #mass-overrides).
std::optional<double> OverrideDensity(const Body& body,
                                      double volumeMm3 = -1.0);

// A body weighed as LAID UP (docs/simulation/README.md#laid-up-mass): the
// mass a simulation's shells give it (fem::LaidUpMasses), and that
// simulation's name. Its centre and inertia stay the solid's, scaled to the
// mass: a body's mass spread as its volume is.
struct LaidUp {
  double massG = 0.0;
  std::string simulation;
};
// By the body's index in the list weighed.
using LaidUpBodies = std::map<size_t, LaidUp>;

// `partShare` is the part's mass (PartMass) shared among the bodies by
// volume, a body with its own mass_g keeping it; refused (nullopt, `error`)
// when those alone weigh more, or when none is left to take the rest.
std::optional<DocumentMass>
MassOfBodies(const std::vector<Body>& bodies, std::string* error = nullptr,
             const std::string& materialOverride = {},
             const LaidUpBodies* laidUp = nullptr,
             const PartShare* partShare = nullptr);

// The part's own mass to share (its PartMass, a from_source one read from
// its source now); nullopt when it has none, or -- `why` set -- when it
// weighs its source's catalogue mass and the source gives none.
std::optional<PartShare> PartShareOf(const Document& part,
                                     std::string* why = nullptr);

// `all` as if only its i-th body had been weighed, keeping what the whole
// reading gave it (a part mass's share).
DocumentMass OnlyBody(const DocumentMass& all, size_t i);

// MassOfBodies over a PART: its bodies and its part mass. What every reader
// that weighs a part calls, so the part mass is in every number.
std::optional<DocumentMass> MassOfPart(const Document& part,
                                       std::string* error = nullptr,
                                       const std::string& materialOverride = {},
                                       const LaidUpBodies* laidUp = nullptr);

} // namespace Measure
