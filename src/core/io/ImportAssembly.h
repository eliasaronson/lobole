// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/CADKernel.h"
#include "core/io/ImportUpAxis.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <functional>
#include <string>
#include <vector>

// Assembly STEP import (docs/interchange/README.md#importing-an-assembly):
// turn a structured STEP into a *plan* the app materializes as part documents
// plus an assembly. Pure core logic — file extraction and transform math live
// here so they are testable without AppState; the ui wrapper only creates
// tabs/occurrences from the result.
namespace interchange {

// One body of a part: an Import feature of its own .brep in the part tab.
struct PlannedBody {
  std::string name;     // the solid's name in the file, else the part's
  std::string brepPath; // extracted geometry, in the PART's centred frame
  bool hasColor = false;
  glm::vec3 color{0.0f};
};

struct PlannedPart {
  std::string name; // unique among planned parts ("Widget", "Widget 2")
  // One per solid of the product: a several-body part is one part. The
  // geometry is centred on the whole part, so its bodies keep their places.
  std::vector<PlannedBody> bodies;
  // The import's resolved up axis, carried explicitly: a .brep has no header,
  // so the part tab stands up on its own. With a turn, or with several
  // bodies, the part also keeps the .brep's origin (`keepOrigin`), which is
  // what the occurrence's R·P·R⁻¹ placement and the bodies' places assume.
  UpAxis upAxis = UpAxis::None;
  double turnDeg = 0.0;
  bool keepOrigin = false;
};

struct PlannedOccurrence {
  size_t part = 0; // index into parts
  std::string name;
  glm::dvec3 position{0.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  // A placement that reflects (a negative determinant) is the part's other
  // hand: a mirrored occurrence of the same part, its own BOM row
  // (docs/assemblies/README.md#mirrored-occurrences), placed by the rigid
  // rest of the transform.
  bool mirror = false;
};

struct AssemblyImportPlan {
  std::vector<PlannedPart> parts;
  std::vector<PlannedOccurrence> occurrences;
  std::string error; // non-empty = the plan failed; nothing was extracted
  UpDecision up;     // what the whole import was turned by, and why
  // What the reader made of the file (ImportedModel::notes) and what the
  // file places that is no part, named: "skipped 2 of 5: \"Lid\" (a surface,
  // not a solid), ..."; empty when everything came in as it is.
  std::string warning;
};

// Extracts one centered .brep per body of each unique product of an
// ALREADY-PARSED model into `destDir` (created if missing): one part per
// product, however often it is placed and however many solids it holds. Each
// occurrence's placement composes the instance transform with the centering
// offset, so materialized parts land exactly where the file put them. Non-rigid
// instance transforms import at their rigid part (rotation+translation of the
// closest similarity) — in practice real CAD writes rigid placements only.
//
// `stepPath` names the source in error messages and the log only — nothing is
// read from it. Parsing is the caller's, because it is by far the expensive
// half: on a 48 MB / 299-product file the XCAF read is ~12 s against ~0.9 s
// for all of the extraction below, so a caller that already holds the model
// (the GUI import worker in ui/ImportJob.cpp probes the structure to decide
// part-vs-assembly) must never pay for it twice.
//
// `onProduct(done, total)` is called after each product is extracted; return
// false from it to abort (the plan then comes back with an error). Null by
// default — the synchronous callers want neither progress nor cancellation.
//
// `up` and `turnDeg` turn the whole assembly (DecideUpAxis against the
// model's header): R is applied to every part in its own tab, and each
// placement P becomes R·P·R⁻¹, so occurrences stay where the file put them,
// turned.
using ExtractionProgress = std::function<bool(size_t done, size_t total)>;
AssemblyImportPlan
BuildAssemblyImportPlan(const CADKernel::ImportedModel& model,
                        const std::string& stepPath, const std::string& destDir,
                        const ExtractionProgress& onProduct = nullptr,
                        UpAxis up = UpAxis::Auto, double turnDeg = 0.0);

// Convenience overload: parse `stepPath` (STEP or IGES, by extension), then
// the above. For callers that do not already hold the model.
AssemblyImportPlan BuildAssemblyImportPlan(const std::string& stepPath,
                                           const std::string& destDir,
                                           UpAxis up = UpAxis::Auto,
                                           double turnDeg = 0.0);

// Reads a STEP or IGES file by its extension (.step/.stp, .igs/.iges) into
// `out`; false when it is neither or cannot be read.
bool LoadStructured(const std::string& path, CADKernel::ImportedModel& out,
                    CADKernel::ImportProgress* progress = nullptr);

} // namespace interchange
