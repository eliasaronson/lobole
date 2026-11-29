// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A beam study over the RPC (docs/simulation/README.md#beam-studies): its
// point loads and supports as add_load reads them, and its answer as
// study_results gives it. The handlers stay in RemoteSimulation.cpp; these
// are the beam's own halves of them.

#include "core/Expression.h" // SymbolTable
#include "core/fem/FemStudy.h"

#include <nlohmann/json.hpp>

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
// `probes`: read `nodes` and `rotation` (study_results; run_study takes
// neither).
nlohmann::json BeamResultsJson(const RpcParams& p, const fem::Study& study,
                               const fem::StudyRuntime& rt, bool stale,
                               bool probes);

// study_probe / study_result on a beam study: `quantity` one of
// member_stress, member_fos (with `member`) or displacement (at `at_mm`),
// the worst over the cases. Refused naming what is accepted.
double BeamProbe(const fem::StudyRuntime& rt, const std::string& quantity,
                 const std::string& member, const glm::dvec3* at,
                 std::string* unit);

} // namespace remote
