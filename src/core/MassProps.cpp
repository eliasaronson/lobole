// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MassProps.h"

#include "cad/CADMaterials.h"
#include "core/mesh/TriMesh.h"

namespace Measure {

std::optional<double> OverrideDensity(const Body& body, double volumeMm3) {
  if (body.massOverride.densityKgM3)
    return body.massOverride.densityKgM3;
  if (!body.massOverride.massG)
    return std::nullopt;
  if (volumeMm3 < 0.0) {
    if (body.IsMesh())
      volumeMm3 = mesh::ComputeMassProperties(*body.mesh).volume;
    else {
      CADShape::MassProps mp;
      if (!body.shape.ComputeMassProps(mp))
        return std::nullopt;
      volumeMm3 = mp.volume;
    }
  }
  if (!(volumeMm3 > 0.0))
    return std::nullopt;
  return *body.massOverride.massG / (volumeMm3 * 1e-6);
}

std::optional<DocumentMass> MassOfBodies(const std::vector<Body>& bodies,
                                         std::string* error,
                                         const std::string& materialOverride,
                                         const LaidUpBodies* laidUp) {
  DocumentMass out;
  // Both moments, because which one is the centre is known only at the end:
  // by mass when every body's density is known, else the volume centroid
  // (and `massKnown` false says which it is).
  glm::dvec3 volumeMoment(0.0), massMoment(0.0);
  for (size_t bi = 0; bi < bodies.size(); bi++) {
    const Body& body = bodies[bi];
    if (body.reference)
      continue; // a Derived ghost weighs nothing here (it is another part)
    CADShape::MassProps mp;
    if (body.IsMesh()) {
      // A mesh body's own triangles, by the divergence theorem: defined only
      // when they close (docs/interchange/README.md#mesh-bodies).
      if (!body.mesh->Closed()) {
        if (error) {
          const std::vector<double> loops = mesh::BoundaryLoops(*body.mesh);
          *error = "body " + body.name + " is an open mesh (" +
                   std::to_string(loops.size()) + " boundary loop" +
                   (loops.size() == 1 ? "" : "s") +
                   "), which encloses no volume: close the holes in "
                   "MeshLab, Blender or the scanning app and re-import it";
        }
        return std::nullopt;
      }
      const mesh::MassProperties m = mesh::ComputeMassProperties(*body.mesh);
      mp.volume = m.volume;
      mp.surfaceArea = m.area;
      mp.centerOfMass = m.centroid;
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
          mp.inertia[r][c] = m.inertia[r][c];
    } else if (const int open = body.shape.OpenPieces(); open > 0) {
      // An open B-Rep -- a surfaces-only STEP, an IGES that did not sew --
      // encloses nothing: its divergence-theorem "volume" and the centre
      // from it are numbers with no body behind them, and a mass override
      // put the catalogue mass at that centre. Refused, as an open mesh is.
      if (error)
        *error = "body " + body.name + " is open (" + std::to_string(open) +
                 " shell" + (open == 1 ? "" : "s") + " or face" +
                 (open == 1 ? "" : "s") +
                 " outside any solid), which encloses no volume, so it has "
                 "no volume or centre of mass: close it in the source CAD, "
                 "or model the part's solid and keep the import as a "
                 "reference";
      return std::nullopt;
    } else if (!body.shape.ComputeMassProps(mp)) {
      if (error)
        *error = "mass properties failed for body " + body.name;
      return std::nullopt;
    }
    BodyMass bm;
    bm.name = body.name;
    bm.material = materialOverride.empty() ? body.material : materialOverride;
    bm.volume = mp.volume;
    bm.surfaceArea = mp.surfaceArea;
    bm.volumeUncertainty = mp.volumeUncertainty;
    bm.areaUncertainty = mp.areaUncertainty;
    bm.unconvergedFaces = mp.unconvergedFaces;
    bm.centerOfMass = mp.centerOfMass;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        bm.inertia[r][c] = mp.inertia[r][c];
    // The material's density, unless the body says what it weighs
    // (MassOverride): an override wins over the material, an occurrence's
    // included, and makes the mass known on a body with no material.
    double density =
        bm.material.empty()
            ? 0.0
            : CADMaterials::MaterialLibrary::GetMaterialOrDefault(bm.material)
                  .density;
    const LaidUp* lu = nullptr;
    if (laidUp != nullptr)
      if (const auto it = laidUp->find(bi); it != laidUp->end())
        lu = &it->second;
    // A laid-up mass was weighed with the density override where the
    // laminate leaves the body's own material, so it wins over that one;
    // a stated mass is the body's mass and wins over both.
    if (lu != nullptr && !body.massOverride.massG && mp.volume > 0.0) {
      // As built: the laminate's mass, spread as the volume is.
      if (body.massOverride.densityKgM3)
        density = *body.massOverride.densityKgM3;
      bm.solidMassG = density * mp.volume * 1e-6;
      density = lu->massG / (mp.volume * 1e-6);
      bm.massSource = "laid_up";
      bm.laidUpIn = lu->simulation;
      out.laidUp.push_back(bm.name);
    } else if (body.massOverride.densityKgM3) {
      density = *body.massOverride.densityKgM3;
      bm.massSource = "density_override";
    } else if (body.massOverride.massG && mp.volume > 0.0) {
      density = *body.massOverride.massG / (mp.volume * 1e-6);
      bm.massSource = "mass_override";
    }
    if (bm.massSource != "material" && bm.massSource != "laid_up")
      out.overridden.push_back(bm.name);
    if (density > 0.0) {
      bm.density = density;
      bm.massKnown = true;
      // A mass override's mass is the one asked, not a round trip of it.
      bm.massG = bm.massSource == "mass_override" ? *body.massOverride.massG
                 : bm.massSource == "laid_up"     ? lu->massG
                                                  : density * mp.volume * 1e-6;
      // g/mm^3 = kg/m^3 * 1e-6.
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
          bm.inertiaGmm2[c][r] = mp.inertia[r][c] * density * 1e-6;
      out.massG += bm.massG;
      massMoment += bm.centerOfMass * bm.massG;
    } else {
      out.massKnown = false;
    }
    out.volume += mp.volume;
    volumeMoment += bm.centerOfMass * mp.volume;
    out.bodies.push_back(std::move(bm));
  }
  if (out.massKnown && out.massG > 0.0) {
    out.centerOfMass = massMoment / out.massG;
    // Each body's own, carried to the common centre (parallel axis).
    for (const BodyMass& bm : out.bodies) {
      const glm::dvec3 d = bm.centerOfMass - out.centerOfMass;
      out.inertiaGmm2 +=
          bm.inertiaGmm2 + bm.massG * (glm::dot(d, d) * glm::dmat3(1.0) -
                                       glm::outerProduct(d, d));
    }
  } else
    out.centerOfMass =
        out.volume > 0.0 ? volumeMoment / out.volume : glm::dvec3(0.0);
  if (!out.massKnown)
    out.massG = 0.0;
  return out;
}

} // namespace Measure
