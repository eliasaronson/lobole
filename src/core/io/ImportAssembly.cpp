// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/ImportAssembly.h"

#include "cad/MeshShape.h"
#include "common/Logger.h"
#include "core/mesh/TriMesh.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cctype>
#include <filesystem>
#include <set>

namespace interchange {

namespace {

// A product name as a filesystem-safe stem.
std::string SanitizeStem(const std::string& name) {
  std::string out;
  for (char c : name) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9') || c == '-' || c == '_';
    out += ok ? c : '_';
  }
  return out.empty() ? "part" : out;
}

} // namespace

bool LoadStructured(const std::string& path, CADKernel::ImportedModel& out,
                    CADKernel::ImportProgress* progress) {
  std::string ext = std::filesystem::path(path).extension().string();
  for (char& c : ext)
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (ext == ".igs" || ext == ".iges")
    return CADKernel::Instance().LoadIGESStructured(path, out, progress);
  if (ext == ".step" || ext == ".stp")
    return CADKernel::Instance().LoadSTEPStructured(path, out, progress);
  return false;
}

AssemblyImportPlan BuildAssemblyImportPlan(const std::string& stepPath,
                                           const std::string& destDir,
                                           UpAxis up, double turnDeg) {
  CADKernel::ImportedModel model;
  if (!LoadStructured(stepPath, model)) {
    AssemblyImportPlan plan;
    plan.error = "could not read '" + stepPath + "' as STEP or IGES";
    return plan;
  }
  return BuildAssemblyImportPlan(model, stepPath, destDir, nullptr, up,
                                 turnDeg);
}

AssemblyImportPlan
BuildAssemblyImportPlan(const CADKernel::ImportedModel& model,
                        const std::string& stepPath, const std::string& destDir,
                        const ExtractionProgress& onProduct, UpAxis up,
                        double turnDeg) {
  AssemblyImportPlan plan;
  plan.up = DecideUpAxis(up, model.origin, turnDeg);
  const glm::dmat4 R = UpAxisRotation(plan.up.applied, turnDeg);
  const bool turned = R != glm::dmat4(1.0);

  if (model.instances.empty()) {
    plan.error = "no importable shapes in '" + stepPath + "'";
    return plan;
  }

  std::error_code ec;
  std::filesystem::create_directories(destDir, ec);
  if (ec) {
    plan.error = "could not create '" + destDir + "': " + ec.message();
    return plan;
  }

  // Parts are products: a product whose shape is several solids reads as
  // one entry per solid, grouped by `part`, and is ONE part of several
  // bodies. Each part's geometry is re-centred on the whole part (parts model
  // around their own origin; the offset moves into the occurrence).
  const auto partKey = [&](size_t product) {
    const size_t k = model.products[product].part;
    return k == SIZE_MAX ? product : k;
  };
  // Points, curves and the surfaces beside a solid make no part
  // (cad::SetAsideLooseGeometry): named, as the import into a part names
  // them, rather than made a tab that cannot build.
  std::vector<bool> wanted(model.products.size(), false);
  std::string skipped;
  size_t skippedCount = 0;
  for (const auto& inst : model.instances) {
    if (inst.product >= model.products.size())
      continue;
    if (inst.setAside.empty()) {
      wanted[inst.product] = true;
      continue;
    }
    skippedCount++;
    const std::string& name = !model.products[inst.product].name.empty()
                                  ? model.products[inst.product].name
                                  : inst.name;
    skipped += (skipped.empty() ? "" : ", ") +
               (name.empty() ? "a shape" : "\"" + name + "\"") + " (" +
               inst.setAside + ")";
  }
  for (const std::string& note : model.notes)
    plan.warning += (plan.warning.empty() ? "" : "; ") + note;
  if (skippedCount > 0)
    plan.warning += (plan.warning.empty() ? "" : "; ") +
                    std::string("skipped ") + std::to_string(skippedCount) +
                    " of " + std::to_string(model.instances.size()) + ": " +
                    skipped;
  std::vector<std::vector<size_t>> bodiesOf(model.products.size());
  for (size_t i = 0; i < model.products.size(); i++)
    if (wanted[i] &&
        (model.products[i].shape.IsValid() || model.products[i].mesh))
      bodiesOf[partKey(i)].push_back(i);
  size_t partsTotal = 0;
  for (const auto& b : bodiesOf)
    partsTotal += b.empty() ? 0 : 1;

  std::vector<glm::dvec3> centers(model.products.size(), glm::dvec3(0.0));
  std::vector<size_t> partOf(model.products.size(), SIZE_MAX);
  std::set<std::string> usedNames;
  for (size_t key = 0; key < model.products.size(); key++) {
    const std::vector<size_t>& bodies = bodiesOf[key];
    if (bodies.empty())
      continue;
    const auto& first = model.products[key];
    glm::dvec3 lo(0.0), hi(0.0);
    for (size_t b = 0; b < bodies.size(); b++) {
      glm::dvec3 min(0.0), max(0.0);
      const auto& body = model.products[bodies[b]];
      if (body.mesh)
        body.mesh->Bounds(min, max);
      else
        body.shape.GetBoundingBox(min, max);
      lo = b == 0 ? min : glm::min(lo, min);
      hi = b == 0 ? max : glm::max(hi, max);
    }
    centers[key] = (lo + hi) * 0.5;

    const std::string& productName =
        first.part == SIZE_MAX ? first.name : first.partName;
    std::string base = !productName.empty()
                           ? productName
                           : "Part " + std::to_string(plan.parts.size() + 1);
    std::string name = base;
    for (int n = 2; usedNames.count(name); n++)
      name = base + " " + std::to_string(n);
    usedNames.insert(name);

    // The part tab turns itself (the .brep is in the file's axes) and keeps
    // the .brep's origin when it does, so the placement below is exact; a
    // part of several bodies keeps it too, each body an Import of its own
    // that would otherwise centre itself.
    PlannedPart part{
        name, {}, plan.up.applied, turnDeg, turned || bodies.size() > 1};
    for (size_t b : bodies) {
      const auto& body = model.products[b];
      // A mesh body's .brep holds its triangles alone, which the Import
      // reads back as a mesh body.
      CADShape centered;
      if (body.mesh) {
        centered = cad::TriangulationShape(mesh::Transformed(
            *body.mesh, glm::translate(glm::dmat4(1.0), -centers[key])));
      } else {
        centered = body.shape.Transformed(glm::dmat4(1.0));
        centered.Translate(-centers[key]);
      }
      const std::string bodyName =
          bodies.size() > 1 && !body.name.empty() ? body.name : name;
      const std::string brep =
          (std::filesystem::path(destDir) /
           (SanitizeStem(name) + "-" + std::to_string(b) + ".brep"))
              .string();
      if (!CADKernel::Instance().SaveBREP(brep, centered)) {
        plan.error = "could not write '" + brep + "'";
        return plan;
      }
      part.bodies.push_back({bodyName, brep, body.hasColor, body.color});
    }
    partOf[key] = plan.parts.size();
    plan.parts.push_back(std::move(part));
    if (onProduct && !onProduct(plan.parts.size(), partsTotal)) {
      plan.error = "import cancelled";
      return plan;
    }
  }
  if (plan.parts.empty()) {
    plan.error = "no valid product geometry in '" + stepPath + "'" +
                 (plan.warning.empty() ? "" : ": " + plan.warning);
    return plan;
  }

  // The part's other hand: its bodies reflected about its own XZ plane, as a
  // mirrored occurrence places them (Document::Mirrored).
  const glm::dmat4 mirrorY = glm::scale(glm::dmat4(1.0), glm::dvec3(1, -1, 1));
  for (size_t i = 0; i < model.instances.size(); i++) {
    const auto& inst = model.instances[i];
    // The bodies of one several-body part placed once are one occurrence.
    if (inst.placement != SIZE_MAX && inst.placement != i)
      continue;
    if (inst.product >= model.products.size() || !inst.setAside.empty())
      continue;
    const size_t key = partKey(inst.product);
    if (partOf[key] == SIZE_MAX)
      continue;
    // Part geometry is centered, so the placement composes the instance
    // transform with the centering offset: world = M * T(center). The part
    // tab holds R * (centred geometry), and the whole file is turned by R,
    // so the occurrence is R * M * T(center) * R^-1.
    glm::dmat4 placed = R * inst.transform *
                        glm::translate(glm::dmat4(1.0), centers[key]) *
                        glm::inverse(R);
    PlannedOccurrence occ;
    // A reflecting placement is the other hand of the same part, not a
    // rotation: quat_cast of it was a wrong turn, silently.
    occ.mirror = glm::determinant(glm::dmat3(placed)) < 0.0;
    if (occ.mirror)
      placed = placed * mirrorY;
    occ.part = partOf[key];
    occ.name = !inst.name.empty() ? inst.name : plan.parts[occ.part].name;
    occ.position = glm::dvec3(placed[3]);
    occ.orientation = glm::normalize(glm::quat_cast(glm::dmat3(placed)));
    plan.occurrences.push_back(std::move(occ));
  }

  LOG_INFO("Assembly import plan: {} parts, {} occurrences from '{}'",
           plan.parts.size(), plan.occurrences.size(), stepPath);
  return plan;
}

} // namespace interchange
