// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/StepExport.h"
#include "cad/MeshShape.h"
#include "cad/XcafDocument.h" // DataExchangeMutex
#include "ui/DerivedActions.h"

#include "core/AssemblySolve.h"
#include "core/Document.h"
#include "core/FitStandards.h"
#include "core/Measure.h"
#include "ui/AppActionsInternal.h" // SlotDoc
#include "ui/AssemblyActions.h"    // PartResolverFor, AssemblyResolverFor
#include "ui/BodyAppearance.h"
#include "ui/DocumentSlots.h" // SlotIndexById

#include <Interface_Static.hxx>
#include <STEPCAFControl_Controller.hxx>

#include <algorithm>
#include <cctype>
#include <functional>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace ui {

namespace {

std::string SlotName(const AppState& state, uint64_t slotId) {
  const std::optional<size_t> i = SlotIndexById(state, slotId);
  return i ? state.parts[*i].name : std::string{};
}

// The faces of `b` painted apart from it (v164), each in its resolved colour
// over the body's `look`.
std::vector<std::pair<int, glm::vec3>> FaceColors(const Body& b,
                                                  const BodyLook& look) {
  std::vector<std::pair<int, glm::vec3>> out;
  for (const auto& [index, fa] : b.faceAppearances)
    out.emplace_back(index, ResolveFaceLook(look, fa.look).Color());
  return out;
}

// The name of the material `b` is made of, "" when none is set: what a 3MF
// names its base material.
std::string MaterialName(const Body& b, const BodyLook& look,
                         const std::string& wears) {
  const std::string& slug = wears.empty() ? b.material : wears;
  return slug.empty() || !look.hasMaterial ? std::string{} : look.mat.name;
}

} // namespace

// Every body of `part` in its on-screen colour, `palette` seeded the way the
// tab showing it seeds it; reference bodies advance the count (the part tab
// draws them) but are never written — they are another part's geometry.
std::vector<CADKernel::StepBody> PartStepBodies(const Document& part,
                                                size_t palette,
                                                const std::string& wears,
                                                std::vector<int>* bodyOf) {
  std::vector<CADKernel::StepBody> out;
  if (bodyOf != nullptr)
    bodyOf->assign(part.GetBodies().size(), -1);
  size_t index = 0;
  for (const Body& b : part.GetBodies()) {
    const size_t i = index++;
    // a placement of another material than its part exports as that
    const BodyLook look = ResolveBodyLook(b, palette, wears);
    if (b.reference)
      continue;
    if (bodyOf != nullptr && (b.IsMesh() || b.shape.IsValid()))
      (*bodyOf)[i] = static_cast<int>(out.size());
    // A mesh body as its triangulation: a tessellated shell in AP242
    // (ExportStep sets the schema for the write).
    if (b.IsMesh()) {
      out.push_back({cad::TriangulationShape(*b.mesh),
                     b.name,
                     look.Color(),
                     {},
                     MaterialName(b, look, wears)});
      continue;
    }
    if (!b.shape.IsValid())
      continue;
    out.push_back({b.shape, b.name, look.Color(), FaceColors(b, look),
                   MaterialName(b, look, wears)});
  }
  return out;
}

void AddPartPmi(const Document& part, const std::vector<int>& bodyOf,
                CADKernel::StepPart& out,
                std::vector<StepExportCounts::NotWritten>& notWritten) {
  const std::vector<Body>& bodies = part.GetBodies();
  // A face as (body, face) in the product, or why not.
  const auto faceOf =
      [&](const ElementRef& ref,
          std::string& why) -> std::optional<CADKernel::StepFace> {
    for (size_t i = 0; i < bodies.size(); i++) {
      const Body& b = bodies[i];
      if (b.createdBy != ref.featureId)
        continue;
      const auto face = b.elementMap.Resolve(ref.name);
      if (!face)
        continue;
      if (b.IsMesh()) {
        why = "face '" + ref.name +
              "' is on a mesh body, whose faces are triangles";
        return std::nullopt;
      }
      if (i >= bodyOf.size() || bodyOf[i] < 0) {
        why = "face '" + ref.name + "' is on a body that is not written";
        return std::nullopt;
      }
      return CADKernel::StepFace{static_cast<size_t>(bodyOf[i]), *face};
    }
    why = "face '" + ref.name + "' no longer resolves";
    return std::nullopt;
  };
  for (const Tolerance& t : part.GetTolerances()) {
    if (t.printedPress) {
      notWritten.push_back(
          {t.id, "a printed press: its band is the print profile's "
                 "allowance, not a specification a supplier can hold"});
      continue;
    }
    std::string why;
    CADKernel::StepDimension d;
    d.id = t.id;
    d.distance = t.IsDistance();
    const auto a = faceOf(t.ref, why);
    const auto b = d.distance ? faceOf(t.ref2, why) : a;
    if (!a || !b) {
      notWritten.push_back({t.id, why});
      continue;
    }
    d.faces = {*a};
    if (d.distance) {
      d.faces2 = {*b};
      const auto dist = Measure::DistanceDetailed(bodies, t.ref, t.ref2);
      if (!dist) {
        notWritten.push_back(
            {t.id, "the distance between its faces could not be measured"});
        continue;
      }
      d.nominal = dist->distance;
    } else {
      const auto el = Measure::Describe(bodies, t.ref);
      if (!el || !el->hasRadius) {
        notWritten.push_back(
            {t.id, "face '" + t.ref.name + "' is not round: it has no size"});
        continue;
      }
      d.nominal = el->radius * 2.0;
    }
    if (!t.isoClass.empty()) {
      // "H7": the letters, the grade, and the case says hole or shaft.
      size_t n = 0;
      while (n < t.isoClass.size() &&
             std::isalpha(static_cast<unsigned char>(t.isoClass[n])))
        n++;
      d.classLetters = t.isoClass.substr(0, n);
      const std::string grade = t.isoClass.substr(n);
      d.hole = n > 0 && std::isupper(static_cast<unsigned char>(t.isoClass[0]));
      const bool digits =
          !grade.empty() && std::all_of(grade.begin(), grade.end(), [](char c) {
            return std::isdigit(static_cast<unsigned char>(c)) != 0;
          });
      if (n == 0 || !digits) {
        notWritten.push_back(
            {t.id, "class '" + t.isoClass + "' is not letters and a grade"});
        continue;
      }
      d.grade = grade == "01" ? -2 : std::stoi(grade);
      if (d.grade < 2) {
        // IT01, IT0 and IT1 cannot be written as a class through
        // OpenCASCADE's writer (CADKernel.cpp, XcafGrade): written as the
        // limits the class gives at this size instead.
        std::string bad;
        const auto band = fits::Limits(d.nominal, t.isoClass, &bad);
        if (!band) {
          notWritten.push_back({t.id, bad});
          continue;
        }
        d.grade = -1;
        d.classLetters.clear();
        d.lower = band->lower;
        d.upper = band->upper;
      }
    } else {
      d.lower = t.lower.value;
      d.upper = t.upper.value;
    }
    out.dimensions.push_back(std::move(d));
  }
  std::set<std::string> letters;
  for (const DatumFeature& df : part.GetDatumFeatures()) {
    std::string why;
    const auto f = faceOf(df.ref, why);
    if (!f) {
      notWritten.push_back({df.id, why});
      continue;
    }
    letters.insert(df.letter);
    out.datums.push_back({df.id, df.letter, *f});
  }
  for (const GeometricTolerance& g : part.GetGeometricTolerances()) {
    std::string why, missing;
    for (const std::string& l : g.fcf.datums)
      if (!letters.contains(l))
        missing += (missing.empty() ? "" : ", ") + l;
    if (!missing.empty()) {
      notWritten.push_back(
          {g.id, "it names datum " + missing + ", which was not written"});
      continue;
    }
    CADKernel::StepGeomTolerance t;
    t.id = g.id;
    t.symbol = GeoSymbolToString(g.fcf.symbol);
    t.zone = g.fcf.tolerance.value;
    t.diameter = g.fcf.diameterZone;
    t.modifier = g.fcf.modifier == MaterialModifier::Mmc   ? 'M'
                 : g.fcf.modifier == MaterialModifier::Lmc ? 'L'
                                                           : 0;
    t.datums = g.fcf.datums;
    for (const ElementRef& r : g.refs) {
      const auto f = faceOf(r, why);
      if (!f)
        break;
      t.faces.push_back(*f);
    }
    if (t.faces.size() != g.refs.size()) {
      notWritten.push_back({g.id, why});
      continue;
    }
    out.tolerances.push_back(std::move(t));
  }
}

std::expected<CADKernel::StepExportModel, std::string>
BuildPartStepModel(const Document& part, const std::string& name, int bodyIndex,
                   std::vector<StepExportCounts::NotWritten>* pmi) {
  const std::vector<Body>& all = part.GetBodies();
  size_t nonReference = 0;
  for (const Body& b : all)
    nonReference += b.reference ? 0 : 1;
  if (nonReference == 0)
    return std::unexpected(
        all.empty()
            ? "no bodies to export"
            : (part.IsReference()
                   ? "this is a reference part; nothing to export"
                   : "only reference bodies (derived ghosts); nothing to "
                     "export"));
  if (bodyIndex >= static_cast<int>(nonReference))
    return std::unexpected("body index out of range");

  // `bodyIndex` counts the non-reference bodies, as get_state lists them.
  std::vector<CADKernel::StepBody> bodies;
  std::vector<int> bodyOf(all.size(), -1);
  size_t palette = 0, listed = 0;
  for (size_t i = 0; i < all.size(); i++) {
    const Body& b = all[i];
    const BodyLook look = ResolveBodyLook(b, palette);
    if (b.reference)
      continue;
    const bool wanted =
        bodyIndex < 0 || listed == static_cast<size_t>(bodyIndex);
    listed++;
    if (wanted && (b.IsMesh() || b.shape.IsValid()))
      bodyOf[i] = static_cast<int>(bodies.size());
    if (wanted && b.IsMesh())
      bodies.push_back({cad::TriangulationShape(*b.mesh),
                        b.name,
                        look.Color(),
                        {},
                        MaterialName(b, look, {})});
    else if (wanted && b.shape.IsValid())
      bodies.push_back({b.shape, b.name, look.Color(), FaceColors(b, look),
                        MaterialName(b, look, {})});
  }
  if (bodies.empty())
    return std::unexpected("the body to export has no valid geometry");

  CADKernel::StepExportModel model;
  model.parts.push_back({name, std::move(bodies)});
  if (pmi != nullptr)
    AddPartPmi(part, bodyOf, model.parts.back(), *pmi);
  model.rootIsAssembly = false;
  model.root = 0;
  return model;
}

std::expected<CADKernel::StepExportModel, std::string>
BuildAssemblyStepModel(AppState& state,
                       std::vector<StepExportCounts::NotWritten>* pmi) {
  if (!state.assembly)
    return std::unexpected("the active document is not an assembly");
  // Flatten is the one tree walk (core/AssemblySolve.h); its leaves carry
  // the levels above them, which is all it takes to write the tree back.
  const auto flat = assembly::Flatten(*state.assembly, PartResolverFor(state),
                                      AssemblyResolverFor(state));
  if (!flat)
    return std::unexpected("the assembly cannot be walked: " + flat.error());

  CADKernel::StepExportModel model;
  model.rootIsAssembly = true;
  model.root = 0;
  model.assemblies.push_back(
      {state.parts[static_cast<size_t>(state.activePart)].name, {}});
  // What each assembly node already holds, by the occurrence id in the
  // document it mirrors: a sub-assembly placed twice is filled once.
  std::vector<std::unordered_set<uint64_t>> holds(1);

  // One product per part, configuration and material (v135): a pawn and a
  // rook of one piece part are two shapes, a maple pawn and a walnut one two
  // products. -1: nothing to write.
  // And per hand (docs/assemblies/README.md#mirrored-occurrences): a
  // mirrored placement is a second product holding the reflected bodies,
  // placed by its rigid placement -- a receiving system sees the two real
  // parts the shop makes, never a reflected instance.
  // And per assembly cut (docs/assemblies/README.md#assembly-cuts): a
  // placement the assembly cuts is a product of its own, its bodies cut.
  std::map<std::tuple<uint64_t, uint64_t, std::string, bool, uint64_t>, long>
      partIndex;
  // PMI once per product. A mirrored or cut product's faces were remade, so
  // what names them names nothing there; and the writer keys datums by
  // letter across the whole file, so a letter a product already wrote is not
  // written again (its frames with it), rather than taken as the other's.
  std::map<std::string, std::string> lettersWritten; // letter -> product
  const auto addPmi =
      [&](const assembly::FlatInstance& inst, const std::string& product,
          const std::vector<int>& bodyOf, CADKernel::StepPart& out) {
        std::vector<StepExportCounts::NotWritten> rows;
        AddPartPmi(*inst.part, bodyOf, out, rows);
        const auto drop = [&](uint64_t id, const std::string& why) {
          rows.push_back({id, why});
        };
        if (inst.mirrored || inst.cutKey != 0) {
          const std::string why =
              std::string("product '") + product + "' is " +
              (inst.mirrored ? "a mirrored placement" : "cut in the assembly") +
              ": its faces were remade, so nothing names them";
          for (const auto& d : out.datums)
            drop(d.id, why);
          for (const auto& d : out.dimensions)
            drop(d.id, why);
          for (const auto& t : out.tolerances)
            drop(t.id, why);
          out.datums.clear();
          out.dimensions.clear();
          out.tolerances.clear();
        }
        std::set<std::string> taken;
        for (auto it = out.datums.begin(); it != out.datums.end();) {
          if (const auto w = lettersWritten.find(it->letter);
              w != lettersWritten.end()) {
            drop(it->id, "datum " + it->letter + " of product '" + product +
                             "': the file already has a datum " + it->letter +
                             " (on '" + w->second +
                             "'), and STEP's writer keys datums by letter");
            taken.insert(it->letter);
            it = out.datums.erase(it);
          } else {
            ++it;
          }
        }
        for (const auto& d : out.datums)
          lettersWritten.emplace(d.letter, product);
        for (auto it = out.tolerances.begin(); it != out.tolerances.end();) {
          std::string named;
          for (const std::string& l : it->datums)
            if (taken.contains(l))
              named += (named.empty() ? "" : ", ") + l;
          if (!named.empty()) {
            drop(it->id, "it names datum " + named + ", which was not written");
            it = out.tolerances.erase(it);
          } else {
            ++it;
          }
        }
        pmi->insert(pmi->end(), rows.begin(), rows.end());
      };
  const auto partFor = [&](const assembly::FlatInstance& inst) -> long {
    const auto key = std::make_tuple(inst.partId, inst.configurationId,
                                     inst.material, inst.mirrored, inst.cutKey);
    const auto it = partIndex.find(key);
    if (it != partIndex.end())
      return it->second;
    // Seeded from the PART, as the assembly renderer seeds it.
    std::vector<int> bodyOf;
    std::vector<CADKernel::StepBody> bodies = PartStepBodies(
        *inst.part, static_cast<size_t>(inst.partId), inst.material, &bodyOf);
    long index = -1;
    if (!bodies.empty()) {
      std::string name = SlotName(state, inst.partId);
      const Document::HandNames& hands = inst.part->GetHandNames();
      if (const std::string& named =
              inst.mirrored ? hands.mirrored : hands.asModelled;
          !named.empty())
        name = named;
      else if (inst.mirrored)
        name += " (mirrored)";
      if (inst.configurationId != 0)
        if (const Configuration* c =
                inst.part->FindConfiguration(inst.configurationId))
          name += " (" + c->name + ")";
      if (!inst.material.empty())
        name += " " + inst.material;
      if (inst.cutKey != 0)
        name += " (cut in assembly)";
      index = static_cast<long>(model.parts.size());
      model.parts.push_back({name, std::move(bodies)});
      if (pmi != nullptr)
        addPmi(inst, name, bodyOf, model.parts.back());
    }
    partIndex.emplace(key, index);
    return index;
  };
  // One assembly per (document, configuration, hand): the placement chooses
  // the configuration, and two configurations of one document differ; a
  // mirrored sub-assembly is the other hand's product, its parts placed by
  // their handed placements
  // (docs/assemblies/README.md#mirrored-sub-assemblies).
  // A placement of a sub-assembly whose parts a cut from above it cuts is
  // not the same contents as another placement of it: it is a node of its
  // own, keyed by its path (the occurrence ids down to it).
  std::set<std::vector<uint64_t>> cutFromAbove;
  for (const assembly::FlatInstance& inst : *flat)
    for (const assembly::FlatInstance::CutHit& hit : inst.cuts)
      for (size_t l = hit.level; l < inst.levels.size(); l++) {
        std::vector<uint64_t> path;
        for (size_t k = 0; k <= l; k++)
          path.push_back(inst.levels[k].occurrenceId);
        cutFromAbove.insert(std::move(path));
      }
  std::map<std::tuple<uint64_t, uint64_t, bool, std::vector<uint64_t>>, size_t>
      asmIndex;

  for (const assembly::FlatInstance& inst : *flat) {
    if (!inst.visible)
      continue;
    const long part = partFor(inst);
    if (part < 0)
      continue;
    size_t node = 0;
    std::vector<uint64_t> path;
    for (const assembly::FlatInstance::Level& level : inst.levels) {
      path.push_back(level.occurrenceId);
      const auto key = std::make_tuple(
          level.assemblyId, level.configurationId, level.mirrored,
          cutFromAbove.contains(path) ? path : std::vector<uint64_t>{});
      auto it = asmIndex.find(key);
      if (it == asmIndex.end()) {
        it = asmIndex.emplace(key, model.assemblies.size()).first;
        model.assemblies.push_back({SlotName(state, level.assemblyId) +
                                        (level.mirrored ? " (mirrored)" : ""),
                                    {}});
        holds.emplace_back();
      }
      const size_t child = it->second;
      if (holds[node].insert(level.occurrenceId).second)
        model.assemblies[node].components.push_back(
            {true, child, level.local, level.name});
      node = child;
    }
    if (holds[node].insert(inst.occurrenceId).second)
      model.assemblies[node].components.push_back(
          {false, static_cast<size_t>(part), inst.local, inst.name});
  }
  if (model.assemblies.front().components.empty())
    return std::unexpected(
        "nothing to export: the assembly places no visible geometry");
  return model;
}

StepExportCounts CountStepModel(const CADKernel::StepExportModel& model) {
  StepExportCounts counts;
  counts.products = model.parts.size();
  if (!model.rootIsAssembly) {
    counts.instances = model.root < model.parts.size() ? 1 : 0;
    counts.bodies =
        counts.instances ? model.parts[model.root].bodies.size() : 0;
    return counts;
  }
  // Placements multiply down the tree: a sub-assembly placed twice places
  // its contents twice. The model is acyclic (built from Flatten's tree).
  std::function<void(size_t)> walk = [&](size_t ai) {
    for (const CADKernel::StepComponent& c : model.assemblies[ai].components) {
      if (c.isAssembly) {
        walk(c.index);
      } else {
        counts.instances++;
        counts.bodies += model.parts[c.index].bodies.size();
      }
    }
  };
  if (model.root < model.assemblies.size())
    walk(model.root);
  return counts;
}

std::expected<StepExportCounts, std::string>
ExportStep(AppState& state, const Document* part, int bodyIndex,
           const std::string& path, bool pmi) {
  RefreshLinks(state); // the gate: docs/modeling/derived.md#copies-that-keep-up
  std::expected<CADKernel::StepExportModel, std::string> model;
  std::vector<StepExportCounts::NotWritten> notWritten;
  std::vector<StepExportCounts::NotWritten>* rows = pmi ? &notWritten : nullptr;
  if (part == nullptr) {
    model = BuildAssemblyStepModel(state, rows);
  } else {
    // The part is named after its tab, wherever it was asked for from.
    std::string name;
    for (size_t i = 0; i < state.parts.size(); i++)
      if (state.parts[i].kind == DocKind::Part && SlotDoc(state, i) == part)
        name = state.parts[i].name;
    model = BuildPartStepModel(*part, name, bodyIndex, rows);
  }
  if (!model)
    return std::unexpected(model.error());
  // A mesh body goes out as a tessellated shell, which only AP242 with
  // tessellation on carries: set for this write and put back
  // (docs/interchange/README.md#mesh-bodies). OpenCASCADE 7.6's writer
  // crashed on one, so there it is refused, naming the body.
  std::string meshName;
  for (const auto& pt : model->parts)
    for (const auto& b : pt.bodies)
      if (meshName.empty() && cad::IsTriangulationShape(b.shape))
        meshName = b.name;
  if (!meshName.empty() && !cad::StepWritesTessellation())
    return std::unexpected(
        "body '" + meshName +
        "' is a mesh, and this build's OpenCASCADE (older than 7.7) cannot "
        "write a mesh to STEP: export it as STL, 3MF (export_print_job), "
        "glTF, OBJ or PLY (export_visual) or BREP");
  // Semantic PMI is AP242's too (docs/interchange/README.md#pmi): one
  // "needs AP242" decision for both. A file with neither is written as
  // before.
  bool hasPmi = false;
  for (const auto& pt : model->parts)
    hasPmi = hasPmi || pt.HasPmi();
  const bool ap242 = !meshName.empty() || hasPmi;
  std::string why;
  bool saved = false;
  size_t split = 0;
  std::vector<CADKernel::StepPmiSkipped> skipped;
  {
    std::scoped_lock exchange(DataExchangeMutex());
    // The statics exist once the STEP controller is initialised, which the
    // writer does when it is made -- AFTER they are set here. In a process
    // whose first STEP write this is, setting them did nothing and the file
    // went out as AP214, its GD&T through the AP214 writer.
    STEPCAFControl_Controller::Init();
    const int schema = Interface_Static::IVal("write.step.schema");
    const int tess = Interface_Static::IVal("write.step.tessellated");
    if (ap242 && !Interface_Static::SetIVal("write.step.schema", 5)) // AP242DIS
      return std::unexpected(std::string(
          "STEP export: the writer's schema could not be set to AP242"));
    if (!meshName.empty())
      Interface_Static::SetIVal("write.step.tessellated", 1); // On
    saved = CADKernel::Instance().SaveSTEPModel(path, *model, &why, &split,
                                                &skipped);
    Interface_Static::SetIVal("write.step.schema", schema);
    Interface_Static::SetIVal("write.step.tessellated", tess);
  }
  if (!saved)
    return std::unexpected("STEP export failed writing " + path + ": " + why);
  StepExportCounts counts = CountStepModel(*model);
  counts.facesSplit = split;
  counts.schema = ap242 ? "AP242" : "AP214";
  std::set<uint64_t> lost;
  for (const auto& k : skipped) {
    lost.insert(k.id);
    notWritten.push_back({k.id, k.why});
  }
  for (const auto& pt : model->parts) {
    for (const auto& d : pt.datums)
      counts.datums += lost.contains(d.id) ? 0 : 1;
    for (const auto& d : pt.dimensions)
      counts.dimensions += lost.contains(d.id) ? 0 : 1;
    for (const auto& t : pt.tolerances)
      counts.tolerances += lost.contains(t.id) ? 0 : 1;
  }
  counts.notWritten = std::move(notWritten);
  return counts;
}

} // namespace ui
