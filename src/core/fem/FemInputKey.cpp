// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The input hash of an FEM run (docs/simulation/README.md#studies-as-jobs).

#include "cad/CADMaterials.h"
#include "core/DatumFrame.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Occurrence.h"
#include "core/fem/FemSolver.h"
#include "core/fem/FemStudy.h"
#include "core/io/Serialization.h"

#include <cmath>

namespace fem {

namespace {

// The algorithm's version: a change to what a solve computes bumps it, so no
// answer stored before (topology results are saved with the project) is
// handed out as one from after.
constexpr const char* kFemAlgorithm = "fem/4";

// The study as evaluated: what the mesher and solver are handed.
nlohmann::json Definition(const Study& study) {
  nlohmann::json j = DocumentIO::StudyToJson(study);
  j.erase("name"); // a label
  j.erase("id");
  return j;
}

// A plastic study also reads each body's hardening curve
// (docs/simulation/README.md#plasticity). Only then, so every other study
// keeps the hash it had before the library had curves.
void HashHardening(inputhash::Hasher& h, const Study& study,
                   const std::vector<Body>& bodies) {
  if (!study.nonlinear.plasticity)
    return;
  h.Str("hardening");
  for (const Body& b : bodies) {
    const CADMaterials::MaterialProperties& m =
        CADMaterials::MaterialLibrary::GetMaterialOrDefault(b.material);
    h.U64(m.hardening.size());
    for (const auto& [stress, strain] : m.hardening) {
      h.F64(stress);
      h.F64(strain);
    }
  }
}

// A thermal study, or a study under a thermal load, also reads each body's
// conductivity, expansion and service limit (docs/simulation/README.md
// #thermal). Only then, so every other study keeps its hash.
void HashThermal(inputhash::Hasher& h, const Study& study,
                 const std::vector<Body>& bodies) {
  if (study.type != AnalysisType::Thermal && !study.thermalLoad.On())
    return;
  h.Str("thermal");
  for (const Body& b : bodies) {
    const CADMaterials::MaterialProperties& m =
        CADMaterials::MaterialLibrary::GetMaterialOrDefault(b.material);
    h.F64(m.conductivityWmK);
    h.F64(m.expansionPerK);
    h.F64(std::isnan(m.serviceMaxC) ? -1e300 : m.serviceMaxC);
    h.Str(m.serviceBasis);
    h.U64(m.bulkConductivity ? 1 : 0);
  }
}

} // namespace

uint64_t StudyInputKey(const Document& doc, const Study& studyIn,
                       const StudySiblings* siblings) {
  Study study = studyIn;
  std::string err;
  if (!EvaluateStudyExprs(study, doc.Symbols(), &err))
    return 0;
  inputhash::Hasher h;
  h.Str(kFemAlgorithm);
  h.Json(Definition(study));
  h.Bodies(doc.GetBodies());
  // A held support in a datum's frame reads that datum where it is now.
  for (const Load& l : study.loads)
    if (l.type == LoadType::Held && l.frame != 0) {
      const Feature* f = doc.FindFeatureById(l.frame);
      h.U64(f && datumframe::IsAnchor(*f) ? 1 : 0);
      if (f && datumframe::IsAnchor(*f)) {
        const glm::dmat4 m = datumframe::Matrix(*f);
        for (int c = 0; c < 4; ++c)
          for (int r = 0; r < 3; ++r)
            h.F64(m[c][r]);
      }
    }
  HashHardening(h, study, doc.GetBodies());
  HashThermal(h, study, doc.GetBodies());
  // A static study under a thermal study's temperature reads that study's
  // definition -- never its result, which it re-solves on its own mesh.
  if (study.thermalLoad.kind == ThermalLoad::Kind::Field)
    for (const auto& [name, value] : study.thermalLoad.fieldVariables) {
      h.Str(name);
      h.F64(value);
    }
  if (study.thermalLoad.kind == ThermalLoad::Kind::FromStudy) {
    const uint64_t from = study.thermalLoad.fromStudy;
    const Study* src =
        siblings && siblings->find ? siblings->find(from) : nullptr;
    if (src == nullptr) {
      h.U64(0);
    } else {
      Study heat = *src;
      if (!EvaluateStudyExprs(heat, doc.Symbols(), &err))
        return 0;
      h.Json(Definition(heat));
    }
  }
  // A static study of a topology result reads that result: its density is
  // an input (docs/topopt/README.md#a-static-study-of-the-optimised-shape).
  if (study.shapeFrom.study != 0) {
    const uint64_t from = study.shapeFrom.study;
    const StudyRuntime* src =
        siblings && siblings->results ? siblings->results(from) : nullptr;
    h.U64(src != nullptr ? src->densityDigest : 0);
  }
  return h.Digest();
}

uint64_t RunInputKey(uint64_t studyKeyWithMode,
                     const ConvergeOptions& converge) {
  if (studyKeyWithMode == 0 || !converge.hasLayerNormal ||
      converge.mode == ConvergeMode::Never)
    return studyKeyWithMode;
  inputhash::Hasher h;
  h.U64(studyKeyWithMode);
  h.Str("layer_normal");
  for (int k = 0; k < 3; ++k)
    h.F64(converge.layerNormal[k]);
  return h.Digest();
}

uint64_t RunInputKey(const Document& doc, const Study& study,
                     const ConvergeOptions& converge,
                     const StudySiblings* siblings) {
  Study withMode = study;
  withMode.converge = converge.mode;
  return RunInputKey(StudyInputKey(doc, withMode, siblings), converge);
}

uint64_t AssemblyStudyInputKey(const AssemblyDocument& asmDoc,
                               const Study& studyIn,
                               const AssemblyStudyContext& ctx) {
  Study study = studyIn;
  std::string err;
  const SymbolTable none;
  if (!EvaluateStudyExprs(study, ctx.symbols ? *ctx.symbols : none, &err))
    return 0;
  inputhash::Hasher h;
  h.Str(kFemAlgorithm);
  h.Str("assembly");
  h.Json(Definition(study));
  for (const Participant& pt : study.participants) {
    if (pt.role == ParticipantRole::Ignored)
      continue;
    const Occurrence* occ = asmDoc.FindById(pt.occurrenceId);
    if (occ == nullptr) {
      h.U64(0);
      continue;
    }
    h.Json(DocumentIO::OccurrenceToJson(*occ));
    if (ctx.placedBodies) {
      const std::vector<Body> bodies = ctx.placedBodies(pt.occurrenceId);
      h.Bodies(bodies);
      HashHardening(h, study, bodies);
      HashThermal(h, study, bodies);
    }
  }
  // A preload reads its screw's joint from the assembly, the screw being
  // no participant (docs/simulation/README.md#bolt-preload): what it read
  // is an input.
  for (const Load& l : study.loads) {
    if (l.type != LoadType::Preload)
      continue;
    h.U64(l.occurrenceId);
    if (!ctx.bolt) {
      h.Str("no bolt");
      continue;
    }
    const PreloadedBolt b = ctx.bolt(l.occurrenceId);
    h.Str(b.why);
    h.Str(b.name);
    for (const glm::dvec3& v : {b.origin, b.axis})
      for (int k = 0; k < 3; ++k)
        h.F64(v[k]);
    for (double v : {b.headAtMm, b.headRadiusMm, b.nutAtMm, b.nutRadiusMm,
                     b.threadFromMm, b.threadToMm, b.boreRadiusMm,
                     b.stiffnessNmm, b.gripMm, b.preloadN.value_or(-1.0)})
      h.F64(v);
    h.U64(b.tapped ? 1 : 0);
    h.U64(b.headOccurrence);
    h.U64(b.nutOccurrence);
    for (uint64_t hw : b.hardware)
      h.U64(hw);
    h.Str(b.preloadBasis);
  }
  return h.Digest();
}

} // namespace fem
