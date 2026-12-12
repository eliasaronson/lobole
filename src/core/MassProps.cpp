// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MassProps.h"

#include "cad/CADMaterials.h"
#include "core/Document.h"
#include "core/mesh/TriMesh.h"

#include <algorithm>
#include <cmath>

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
                                         const LaidUpBodies* laidUp,
                                         const PartShare* partShare) {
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
    }
    if (bm.massSource == "density_override" || bm.massSource == "mass_override")
      bm.basis = body.massOverride.basis;
    out.volume += mp.volume;
    volumeMoment += bm.centerOfMass * mp.volume;
    out.bodies.push_back(std::move(bm));
  }
  // The part's mass (PartMass), shared by volume among every body that
  // does not state its own mass_g: those keep theirs, the rest weigh what
  // is left, whatever their material or density says.
  if (partShare != nullptr) {
    double fixed = 0.0, shareVolume = 0.0;
    for (const BodyMass& bm : out.bodies)
      if (bm.massSource == "mass_override")
        fixed += bm.massG;
      else
        shareVolume += bm.volume;
    const double left = partShare->massG - fixed;
    if (left < -1e-9 * partShare->massG) {
      if (error)
        *error = "the part weighs " + std::to_string(partShare->massG) +
                 " g (its part mass), less than the " + std::to_string(fixed) +
                 " g its bodies' own mass_g overrides state";
      return std::nullopt;
    }
    if (!(shareVolume > 0.0) && left > 1e-9 * partShare->massG) {
      if (error)
        *error = "the part weighs " + std::to_string(partShare->massG) +
                 " g (its part mass), but every body states its own mass_g "
                 "(" +
                 std::to_string(fixed) + " g): no body is left to take the " +
                 std::to_string(left) + " g between them";
      return std::nullopt;
    }
    std::vector<std::string> overridden;
    for (BodyMass& bm : out.bodies) {
      if (bm.massSource == "mass_override") {
        overridden.push_back(bm.name);
        continue;
      }
      if (bm.massSource == "laid_up") // the part's mass wins over it
        out.laidUp.erase(
            std::remove(out.laidUp.begin(), out.laidUp.end(), bm.name),
            out.laidUp.end());
      bm.massSource = "part_mass";
      bm.basis = partShare->basis;
      bm.laidUpIn.clear();
      bm.massKnown = true;
      bm.massG = shareVolume > 0.0 ? left * bm.volume / shareVolume : 0.0;
      bm.density = bm.volume > 0.0 ? bm.massG / (bm.volume * 1e-6) : 0.0;
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
          bm.inertiaGmm2[c][r] = bm.inertia[r][c] * bm.density * 1e-6;
      // A mass past what a double can spread over a body's volume: refused
      // rather than weighed as infinite (or NaN downstream).
      bool finite = std::isfinite(bm.density);
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
          finite = finite && std::isfinite(bm.inertiaGmm2[c][r]);
      if (!finite) {
        if (error)
          *error = "the part weighs " + std::to_string(partShare->massG) +
                   " g (its part mass): over body '" + bm.name +
                   "' that is a density and an inertia past any number";
        return std::nullopt;
      }
      overridden.push_back(bm.name);
    }
    out.overridden = std::move(overridden);
  }
  for (const BodyMass& bm : out.bodies) {
    if (!bm.massKnown) {
      out.massKnown = false;
      continue;
    }
    out.massG += bm.massG;
    massMoment += bm.centerOfMass * bm.massG;
    // What part of the total each source is (by_source): the material's,
    // a laid-up one, or a declared one by its basis.
    const std::string key =
        bm.massSource == "material" || bm.massSource == "laid_up"
            ? bm.massSource
            : std::string(MassBasisName(bm.basis));
    out.bySource[key] += bm.massG;
  }
  if (!out.massKnown)
    out.bySource.clear();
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

std::optional<PartShare> PartShareOf(const Document& part, std::string* why) {
  const PartMass& pm = part.GetPartMass();
  if (!pm.Any())
    return std::nullopt;
  if (pm.massG)
    return PartShare{*pm.massG, pm.basis};
  const partsource::Source& src = part.PartSource();
  if (src.kind == partsource::Kind::Bought && src.catalogueMassG)
    return PartShare{*src.catalogueMassG, pm.basis};
  if (why)
    *why = "the part weighs its source's catalogue mass (set_part_mass "
           "from_source), and its source gives none: set one with "
           "set_part_source catalogue_mass_g, or state the mass";
  return std::nullopt;
}

std::optional<DocumentMass> MassOfPart(const Document& part, std::string* error,
                                       const std::string& materialOverride,
                                       const LaidUpBodies* laidUp) {
  std::string why;
  const std::optional<PartShare> share = PartShareOf(part, &why);
  if (!why.empty()) {
    if (error)
      *error = why;
    return std::nullopt;
  }
  return MassOfBodies(part.GetBodies(), error, materialOverride, laidUp,
                      share ? &*share : nullptr);
}

DocumentMass OnlyBody(const DocumentMass& all, size_t i) {
  DocumentMass out;
  const BodyMass& bm = all.bodies.at(i);
  out.bodies = {bm};
  out.volume = bm.volume;
  out.centerOfMass = bm.centerOfMass;
  out.massKnown = bm.massKnown;
  out.massG = bm.massKnown ? bm.massG : 0.0;
  out.inertiaGmm2 = bm.inertiaGmm2;
  if (bm.massSource != "material" && bm.massSource != "laid_up")
    out.overridden = {bm.name};
  if (bm.massSource == "laid_up")
    out.laidUp = {bm.name};
  if (bm.massKnown)
    out.bySource[bm.massSource == "material" || bm.massSource == "laid_up"
                     ? bm.massSource
                     : std::string(MassBasisName(bm.basis))] = bm.massG;
  return out;
}

} // namespace Measure
