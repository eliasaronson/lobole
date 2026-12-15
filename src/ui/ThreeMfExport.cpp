// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/ThreeMfExport.h"

#include "cad/CADKernel.h"
#include "cad/MeshShape.h"
#include "common/DesignerVersion.h"
#include "core/Document.h"
#include "core/Measure.h"
#include "core/io/Serialization.h" // WriteTextAtomic, AtomicTargetOk
#include "core/io/ThreeMf.h"
#include "ui/AppActionsInternal.h" // SlotDoc
#include "ui/AppState.h"
#include "ui/DerivedActions.h" // RefreshLinks
#include "ui/StepExport.h"
#include "ui/StlExport.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <unordered_map>
#include <utility>

namespace ui {

namespace {

// The viewport's colours are linear; a 3MF displaycolor is sRGB.
float SrgbOf(float linear) {
  const float c = std::clamp(linear, 0.0f, 1.0f);
  return c <= 0.0031308f ? 12.92f * c
                         : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

glm::vec3 Srgb(const glm::vec3& linear) {
  return {SrgbOf(linear.r), SrgbOf(linear.g), SrgbOf(linear.b)};
}

// One base material per (name, displayed colour), shared by every object
// that wears it.
struct Materials {
  threemf::Model& model;
  std::map<std::pair<std::string, std::string>, int> index;
  int Of(const std::string& name, const glm::vec3& linear) {
    const glm::vec3 srgb = Srgb(linear);
    const auto key = std::make_pair(name, threemf::DisplayColor(srgb));
    const auto it = index.find(key);
    if (it != index.end())
      return it->second;
    const int i = static_cast<int>(model.materials.size());
    model.materials.push_back({name, srgb});
    index.emplace(key, i);
    return i;
  }
};

// Welded by exact position: a tessellation repeats a shared edge's nodes on
// each face, bit for bit, and a slicer reads a mesh whose faces do not share
// vertices as open. Degenerate triangles left by the weld are dropped. Each
// triangle keeps the B-Rep face it came from.
void Weld(const CADShape::Mesh& mesh, threemf::Object& o,
          std::vector<uint32_t>& faces) {
  struct KeyHash {
    size_t operator()(const std::array<uint32_t, 3>& k) const {
      return (static_cast<size_t>(k[0]) * 73856093u) ^
             (static_cast<size_t>(k[1]) * 19349663u) ^
             (static_cast<size_t>(k[2]) * 83492791u);
    }
  };
  std::unordered_map<std::array<uint32_t, 3>, uint32_t, KeyHash> index;
  std::vector<uint32_t> remap(mesh.vertices.size());
  for (size_t i = 0; i < mesh.vertices.size(); i++) {
    const glm::vec3& p = mesh.vertices[i].position;
    std::array<uint32_t, 3> k{};
    std::memcpy(k.data(), &p.x, sizeof(float));
    std::memcpy(k.data() + 1, &p.y, sizeof(float));
    std::memcpy(k.data() + 2, &p.z, sizeof(float));
    const auto [it, fresh] =
        index.emplace(k, static_cast<uint32_t>(o.vertices.size()));
    if (fresh)
      o.vertices.emplace_back(p.x, p.y, p.z);
    remap[i] = it->second;
  }
  for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
    const std::array<uint32_t, 3> tri{remap[mesh.indices[t]],
                                      remap[mesh.indices[t + 1]],
                                      remap[mesh.indices[t + 2]]};
    if (tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2])
      continue;
    o.triangles.push_back(tri);
    faces.push_back(
        t / 3 < mesh.triangleFaces.size() ? mesh.triangleFaces[t / 3] : 0u);
  }
}

// Closed and consistently wound: every directed edge once, and its reverse
// once -- what 3MF asks of a mesh.
bool Closed(const std::vector<std::array<uint32_t, 3>>& tris) {
  std::unordered_map<uint64_t, int> directed;
  directed.reserve(tris.size() * 3);
  for (const auto& t : tris)
    for (int k = 0; k < 3; k++) {
      const uint64_t a = t[k], b = t[(k + 1) % 3];
      if (++directed[(a << 32) | b] > 1)
        return false;
    }
  for (const auto& [key, n] : directed) {
    const uint64_t a = key >> 32, b = key & 0xFFFFFFFFull;
    if (!directed.contains((b << 32) | a))
      return false;
  }
  return !tris.empty();
}

std::string TabNameOf(AppState& state, const Document* part) {
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Part && SlotDoc(state, i) == part)
      return state.parts[i].name;
  return {};
}

std::string MmText(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.4g", v);
  return buf;
}

} // namespace

std::expected<ThreeMfExportResult, std::string>
Export3mf(AppState& state, const Document* part, int bodyIndex,
          std::optional<double> deflectionMm, const std::string& path) {
  if (std::string why; !DocumentIO::AtomicTargetOk(path, &why))
    return std::unexpected(why);
  if (part == nullptr && !state.assembly)
    return std::unexpected("3MF export writes a part or an assembly; the "
                           "active document is neither");
  if (part == nullptr && bodyIndex >= 0)
    return std::unexpected("`body` picks one of a PART's bodies; an assembly "
                           "writes every placed body");
  ThreeMfExportResult r;
  if (part != nullptr) {
    const auto chords =
        PartChordDeviation(*part, deflectionMm, "deflection_mm");
    if (!chords)
      return std::unexpected(chords.error());
    r.deflectionMm = chords->mm;
    r.deflectionFrom = chords->from;
    r.smallestGapSideMm = chords->smallestGapSideMm;
    r.chordShare = chords->chordShare;
    r.warning = chords->warning;
  } else {
    if (deflectionMm && !(std::isfinite(*deflectionMm) && *deflectionMm > 0.0))
      return std::unexpected(
          "deflection_mm must be a positive chord deviation in mm, not " +
          MmText(*deflectionMm));
    r.deflectionMm = deflectionMm.value_or(kUnprintedDeflectionMm);
    r.deflectionFrom = deflectionMm ? "asked" : "default";
  }

  // STEP's structure, names and colours: one walk for both formats.
  RefreshLinks(state); // the gate: docs/modeling/derived.md#copies-that-keep-up
  std::string title;
  std::expected<CADKernel::StepExportModel, std::string> step;
  if (part != nullptr) {
    title = TabNameOf(state, part);
    step = BuildPartStepModel(*part, title, bodyIndex);
  } else {
    title = state.parts[static_cast<size_t>(state.activePart)].name;
    step = BuildAssemblyStepModel(state);
  }
  if (!step)
    return std::unexpected(step.error());

  threemf::Model m;
  m.metadata.emplace_back("Title", title.empty() ? "Loböle export" : title);
  m.metadata.emplace_back("Application",
                          std::string("Loböle ") + LOBOLE_VERSION);
  Materials materials{m, {}};

  // Every product: a mesh object per body, and when it has several, an
  // object of them as components -- one item a slicer can still take apart.
  std::vector<size_t> partObject(step->parts.size());
  for (size_t p = 0; p < step->parts.size(); p++) {
    const CADKernel::StepPart& sp = step->parts[p];
    std::vector<size_t> bodyObjects;
    for (const CADKernel::StepBody& b : sp.bodies) {
      const bool asMesh = cad::IsTriangulationShape(b.shape);
      // A mesh body's own triangles: meshing a triangulation-only shape
      // leaves it as it is. A B-Rep is meshed on a copy, so the document's
      // own (display) triangulation is not changed by the export.
      const CADShape::Mesh mesh =
          asMesh ? b.shape.GenerateMesh(r.deflectionMm)
                 : b.shape.GenerateMeshDetached(r.deflectionMm);
      threemf::Object o;
      o.name = !b.name.empty() ? b.name : sp.name;
      if (sp.bodies.size() == 1 && !sp.name.empty())
        o.name = sp.name;
      std::vector<uint32_t> faces;
      Weld(mesh, o, faces);
      if (o.triangles.empty())
        continue; // nothing a slicer could hold
      const std::string base = !b.material.empty() ? b.material : o.name;
      o.material = materials.Of(base, b.color.value_or(glm::vec3(0.8f)));
      if (!b.faceColors.empty()) {
        std::map<uint32_t, int> own;
        for (const auto& [face, color] : b.faceColors)
          own[static_cast<uint32_t>(face)] = materials.Of(
              base + " (face " + std::to_string(face) + ")", color);
        o.triangleMaterials.assign(o.triangles.size(), -1);
        for (size_t t = 0; t < faces.size(); t++)
          if (const auto it = own.find(faces[t]); it != own.end())
            o.triangleMaterials[t] = it->second;
      }
      const bool sourceSound =
          asMesh || Measure::AnalyzeWatertight(b.shape).watertight;
      if (!sourceSound || !Closed(o.triangles))
        r.notWatertight.push_back(o.name);
      r.meshBodies += asMesh ? 1 : 0;
      r.triangles += o.triangles.size();
      r.meshes++;
      bodyObjects.push_back(m.objects.size());
      m.objects.push_back(std::move(o));
    }
    if (bodyObjects.empty())
      return std::unexpected("'" + sp.name +
                             "' meshes to no triangles: nothing to write");
    if (bodyObjects.size() == 1) {
      partObject[p] = bodyObjects.front();
      continue;
    }
    threemf::Object holder;
    holder.name = sp.name;
    for (size_t bo : bodyObjects)
      holder.components.push_back({bo, glm::dmat4(1.0)});
    r.components += holder.components.size();
    partObject[p] = m.objects.size();
    m.objects.push_back(std::move(holder));
  }

  if (!step->rootIsAssembly) {
    m.items.push_back({partObject[step->root], glm::dmat4(1.0), {}, false});
  } else {
    // A sub-assembly is an object of its placements, written after every
    // object it places (a sub-assembly two others hold is written once).
    std::vector<long> asmObject(step->assemblies.size(), -1);
    std::vector<char> onPath(step->assemblies.size(), 0);
    std::function<std::expected<size_t, std::string>(
        const CADKernel::StepComponent&)>
        objectOf = [&](const CADKernel::StepComponent& c)
        -> std::expected<size_t, std::string> {
      if (!c.isAssembly)
        return partObject[c.index];
      if (asmObject[c.index] >= 0)
        return static_cast<size_t>(asmObject[c.index]);
      if (onPath[c.index])
        return std::unexpected("the assembly holds itself");
      onPath[c.index] = 1;
      const CADKernel::StepAssembly& sa = step->assemblies[c.index];
      threemf::Object o;
      o.name = sa.name;
      for (const CADKernel::StepComponent& child : sa.components) {
        const auto at = objectOf(child);
        if (!at)
          return at;
        o.components.push_back({*at, child.local});
      }
      onPath[c.index] = 0;
      r.components += o.components.size();
      asmObject[c.index] = static_cast<long>(m.objects.size());
      m.objects.push_back(std::move(o));
      return static_cast<size_t>(asmObject[c.index]);
    };
    // The top level's placements are the build: each an item, named as its
    // occurrence.
    for (const CADKernel::StepComponent& c :
         step->assemblies[step->root].components) {
      const auto at = objectOf(c);
      if (!at)
        return std::unexpected(at.error());
      m.items.push_back({*at, c.local, c.name, false});
    }
  }
  r.objects = m.objects.size();
  r.items = m.items.size();
  r.materials = m.materials.size();

  std::string bytes;
  try {
    bytes = threemf::Archive(m);
  } catch (const std::exception& e) {
    return std::unexpected(e.what());
  }
  if (std::string why; !DocumentIO::WriteTextAtomic(path, bytes, &why))
    return std::unexpected("could not write " + path + ": " + why);
  return r;
}

std::string ThreeMfExportSummary(const ThreeMfExportResult& r) {
  std::string s = std::to_string(r.objects) + " objects, " +
                  std::to_string(r.triangles) + " triangles, chords " +
                  MmText(r.deflectionMm) + " mm";
  if (!r.notWatertight.empty())
    s += ", " + std::to_string(r.notWatertight.size()) + " not watertight";
  return s;
}

} // namespace ui
