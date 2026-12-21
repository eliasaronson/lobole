// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// STEP export (docs/interchange/README.md#exporting-step): the one place that
// turns a document into what CADKernel::SaveSTEPModel writes. The RPC and
// the Export dialog both come through here, so a file carries the same
// names, colours and structure whichever way it was asked for. (The tube
// shop writes single members, so it builds its one-product model itself.)

#include "cad/CADKernel.h"
#include "ui/AppState.h"

#include <cstddef>
#include <expected>
#include <string>
#include <vector>

class Document;

namespace ui {

struct StepExportCounts {
  size_t bodies = 0;    // placed body shapes (an occurrence of a 2-body part
                        // counts 2): what the file holds, solid by solid
  size_t products = 0;  // distinct (part, configuration, material) written
  size_t instances = 0; // placed parts (1 for a part export)
  // Faces written as two halves, so the file reads back with this many
  // faces more than the part has (docs/interchange/README.md#step-round-trip).
  size_t facesSplit = 0;
  // Semantic PMI (docs/interchange/README.md#pmi): the schema the file was
  // written in, what went in, and every item of the model's GD&T that did
  // not, by its id with why. Nothing is dropped without a row.
  struct NotWritten {
    uint64_t id = 0;
    std::string why;
  };
  std::string schema = "AP214";
  size_t datums = 0, dimensions = 0, tolerances = 0;
  std::vector<NotWritten> notWritten;
};

// Every body of `part` in its on-screen colour, `palette` seeded the way
// the tab showing it seeds it, `wears` a placement's material ("" = the
// part's own); reference bodies are never written. What an assembly's
// product holds: STEP, 3MF and the MJCF/URDF meshes read it.
// `bodyOf`, when given, gets each of the part's bodies' index in the
// result, -1 for one not written.
std::vector<CADKernel::StepBody>
PartStepBodies(const Document& part, size_t palette,
               const std::string& wears = {},
               std::vector<int>* bodyOf = nullptr);

// The part's tolerances, datum features and geometric tolerances as
// `out`'s PMI, each face named by (body, face) through `bodyOf`
// (PartStepBodies'); what cannot be written goes to `notWritten` with why:
// a printed press (its band is the print profile's allowance, not a
// specification a supplier can hold), a face that no longer resolves or is
// on a body not written or a mesh body, a frame naming a datum feature that
// was not written.
void AddPartPmi(const Document& part, const std::vector<int>& bodyOf,
                CADKernel::StepPart& out,
                std::vector<StepExportCounts::NotWritten>& notWritten);

// A part: one product named `name`, one named solid per non-reference body
// (only `bodyIndex`'s when >= 0; it indexes the non-reference bodies, as
// get_state lists them). Refuses a part with nothing to write.
std::expected<CADKernel::StepExportModel, std::string>
BuildPartStepModel(const Document& part, const std::string& name,
                   int bodyIndex = -1,
                   std::vector<StepExportCounts::NotWritten>* pmi = nullptr);

// The ACTIVE assembly, as its tree: every part once per (part,
// configuration, material) -- a product named "part (configuration)
// material", each placement in its configuration -- placed by reference;
// every sub-assembly once per (document, configuration), nested. Hidden and
// suppressed occurrences are left out, as the viewport leaves them out.
//
// With `pmi`, each part product carries its part's PMI, written once per
// product; a mirrored or assembly-cut product's faces were remade, so its
// PMI is listed in `pmi` and not written, and so is a datum letter another
// product already wrote (OpenCASCADE's writer keys datums by letter across
// the file).
std::expected<CADKernel::StepExportModel, std::string> BuildAssemblyStepModel(
    AppState& state, std::vector<StepExportCounts::NotWritten>* pmi = nullptr);

// Build + write. `part` null exports the active assembly; otherwise that part,
// named after its tab. `pmi` writes the model's GD&T as semantic PMI in
// AP242; false writes the geometry alone, as the file was before PMI.
std::expected<StepExportCounts, std::string>
ExportStep(AppState& state, const Document* part, int bodyIndex,
           const std::string& path, bool pmi = true);

// What a model holds, for the RPC's reply and the tests.
StepExportCounts CountStepModel(const CADKernel::StepExportModel& model);

} // namespace ui
