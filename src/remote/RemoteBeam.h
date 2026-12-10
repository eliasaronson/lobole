// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A beam study over the RPC (docs/simulation/README.md#beam-studies): its
// point loads and supports as add_load reads them, and its answer as
// study_results gives it. The handlers stay in RemoteSimulation.cpp; these
// are the beam's own halves of them.

#include "core/Expression.h" // SymbolTable
#include "core/fem/FemStudy.h"
#include "remote/results/SimulationResults.h"

class Document;
class RpcParams;

namespace fem {
struct StudyRuntime;
}

namespace remote {

// The keys a beam load takes, for refusing a solid one's on a beam study
// and these on a solid one.
inline constexpr const char* kBeamLoadKeys[] = {"point_mm", "points_mm",
                                                "joint", "link", "moment_nmm"};

// Reads a beam study's add_load into `l` (its type already read): the
// anchor, the type's own quantities, its case. Every key checked and the
// anchor resolved onto `part`'s frame before anything changes; refused with
// the reason (a key another type takes, a point too far from every path).
void ReadBeamLoad(const RpcParams& p, fem::Load& l, const Document& part,
                  const fem::Study& study, const SymbolTable& symbols);

// A beam study's answer: per case its members, reactions, load points (and
// with `nodes: true` every node), the frame's joints and what was not
// modelled, the probes `rotation` asks for, and a receipt.
// `probes`: study_results' params, read for `nodes`, `rotation` and
// `members`; null for run_study, which takes none of them.
BeamStudyResult BeamResultsOf(const fem::Study& study,
                              const fem::StudyRuntime& rt, bool stale,
                              const RpcParams* probes);

} // namespace remote
