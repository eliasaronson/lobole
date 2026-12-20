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
};

// Every body of `part` in its on-screen colour, `palette` seeded the way
// the tab showing it seeds it, `wears` a placement's material ("" = the
// part's own); reference bodies are never written. What an assembly's
// product holds: STEP, 3MF and the MJCF/URDF meshes read it.
std::vector<CADKernel::StepBody> PartStepBodies(const Document& part,
                                                size_t palette,
                                                const std::string& wears = {});

// A part: one product named `name`, one named solid per non-reference body
// (only `bodyIndex`'s when >= 0; it indexes the non-reference bodies, as
// get_state lists them). Refuses a part with nothing to write.
std::expected<CADKernel::StepExportModel, std::string>
BuildPartStepModel(const Document& part, const std::string& name,
                   int bodyIndex = -1);

// The ACTIVE assembly, as its tree: every part once per (part,
// configuration, material) -- a product named "part (configuration)
// material", each placement in its configuration -- placed by reference;
// every sub-assembly once per (document, configuration), nested. Hidden and
// suppressed occurrences are left out, as the viewport leaves them out.
std::expected<CADKernel::StepExportModel, std::string>
BuildAssemblyStepModel(AppState& state);

// Build + write. `part` null exports the active assembly; otherwise that part,
// named after its tab.
std::expected<StepExportCounts, std::string>
ExportStep(AppState& state, const Document* part, int bodyIndex,
           const std::string& path);

// What a model holds, for the RPC's reply and the tests.
StepExportCounts CountStepModel(const CADKernel::StepExportModel& model);

} // namespace ui
