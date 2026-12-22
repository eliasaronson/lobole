// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include "ui/DisplayPose.h"
#include <nlohmann/json.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ui {
struct AppState;
}
namespace attach {
struct LeafRef;
struct Report;
} // namespace attach
namespace assembly {
struct SolveError;
}

// Assembly RPC handlers (add_occurrence..) carved out of RemoteServer's
// HandleSemantic if-chain. Returns the result json if `method` is one of them,
// std::nullopt otherwise. Act on the active assembly tab / project.
namespace remote {

std::optional<nlohmann::json> HandleAssemblyRpc(ui::AppState& state,
                                                const std::string& method,
                                                const RpcParams& params);

// check_attachment waits on an `attachment` background job instead of
// measuring on the frame (docs/ui/long-operations.md#the-attachment-check):
// read and prepared here, answered when the job lands. nullptr: dispatch it
// now (not an assembly tab, or a request the handler refuses in its own
// words).
std::unique_ptr<Parking> ParkAssemblyRequest(ui::AppState& state,
                                             const std::string& method,
                                             const RpcParams& params);

// A set_active_part that leaves the active assembly while its parts are
// still meshing stops that tessellation job first, and the pump then has no
// workers to park it behind: what the job meshes has nowhere to go once the
// tab is left (the next sync would cancel it), and waiting for it made a tab
// switch on the FS car as long as the whole car's meshing
// (docs/assemblies/README.md#opening-a-big-assembly). True when it stopped
// one. A request it cannot read is left to the handler to refuse.
bool LeaveAssemblyMeshing(ui::AppState& state, const std::string& method,
                          const nlohmann::json& params);

// check_attachment's answer (its row's `returns`), for a caller that ran
// the check itself: the `attached` requirement on its worker.
nlohmann::json AttachmentJson(const attach::Report& report);

// `ground` as check_attachment takes it, for `method`; empty when not given.
std::vector<attach::LeafRef> GroundRefs(const RpcParams& p,
                                        const std::string& method);

// What an errored_mates counts, named
// (docs/assemblies/README.md#errors-inside-a-flexible-placement): the rows
// of `errors`, and those of the active assembly as the dispatcher puts them
// beside an errored_mates (null when nothing is in error).
struct SolveErrorRow;
std::vector<SolveErrorRow>
SolveErrorRowsOf(const std::vector<assembly::SolveError>& errors);
nlohmann::json SolveErrorsJson(const ui::AppState& state);

// A pose's `occurrences`, `mates`, `spins` and `routes`, read and checked
// (docs/assemblies/README.md#display-poses): set_display_pose's, and the
// `pose` of a render_still sub-frame. Whether the assembly has them is
// ui::PrepareDisplayPose's to say.
ui::DisplayPoseRequest ReadDisplayPose(const RpcParams& p);
// What set_display_pose answers about a pose drawn with `routes`.
struct DisplayPoseShown;
DisplayPoseShown DisplayPoseShownOf(
    const ui::DisplayPoseOutcome& done,
    const std::vector<ui::DisplayPoseOutcome::StaleRoute>& routes);

// One row per RPC this module dispatches (for the describe endpoint).
std::span<const MethodDoc> AssemblyMethodDocs();

} // namespace remote
