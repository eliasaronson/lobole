// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A shell model over the RPC (docs/simulation/README.md#shell-studies): what
// a shell of the geometry step resolves to, and a shell body's part of a
// study's answer. The handlers stay in RemoteSimulation.cpp.

#include "remote/results/SimulationResults.h"

#include <nlohmann/json.hpp>

class Document;

namespace fem {
struct ResolvedShell;
struct StudyBodyResult;
} // namespace fem

namespace remote {

// A resolved shell: its body, its faces with their walls, the volume they
// model against the body's, and the faces it leaves out.
SimShellPlan ShellPlanOf(const Document& part, const fem::ResolvedShell& r);

// A shell body's model and its surfaces' peaks for case `k` (-1: the
// result's own): elements, faces and walls, what is left out, and the
// peak von Mises at the top, the mid-surface and the bottom.
nlohmann::json ShellBodyJson(const Document* part,
                             const fem::StudyBodyResult& b, int k);

} // namespace remote
