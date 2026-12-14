// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/MotionClearance.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteParking.h"
#include "remote/RpcParams.h"
#include "remote/results/MotionResults.h"
#include <nlohmann/json.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

class AssemblyDocument;
namespace ui {
struct AppState;
}

// Motion study RPCs (docs/assemblies/README.md#motion-studies): define a study
// on the active assembly, run it (synchronously or as a background job), read
// the collision table, scrub a pose, export the animation. Returns the result
// json when `method` is one of them, std::nullopt otherwise.
namespace remote {

std::optional<nlohmann::json> HandleMotionRpc(ui::AppState& state,
                                              const std::string& method,
                                              const RpcParams& params);

std::span<const MethodDoc> MotionMethodDocs();

// check_followers (docs/assemblies/relations.md#the-follower-check): per
// contact relation, over the study's stored run. Throws a refusal; the
// result is {study, speed_rpm?, relations: [...]}. `relations` empty means
// every contact relation in the active assembly.
nlohmann::json CheckFollowers(ui::AppState& state, uint64_t study,
                              const std::vector<uint64_t>& relations,
                              std::optional<double> speedRpm,
                              std::optional<double> maxPressureDeg);

// motion_clearance's parameters (docs/assemblies/README.md
// #nearest-approach-over-a-motion), read and checked before anything runs:
// the studies (`one`, or `studies`, not both) and what to measure. Throws a
// refusal naming the key and what it takes.
struct NearestCall {
  std::vector<uint64_t> studies;
  motion::NearestAsk ask;
};
NearestCall ReadNearestCall(const nlohmann::json& p, const char* one);
// Every study there and able to run, every chain resolving: the refusals a
// motion_clearance makes before anything runs.
void CheckNearestCall(ui::AppState& state, const AssemblyDocument& asmDoc,
                      const NearestCall& call);

// A motion_clearance waits on its `motion_clearance` job instead of
// measuring on the frame (docs/architecture.md#requests-that-wait); null
// when the call is refused (the handler then refuses it in its own words)
// or is not one.
std::unique_ptr<Parking> ParkMotionRequest(ui::AppState& state,
                                           const std::string& method,
                                           const RpcParams& params);

// The measured pairs as motion_clearance answers them.
MotionClearanceAnswer NearestAnswerOf(const NearestCall& call,
                                      const motion::NearestIn& in,
                                      const motion::NearestOut& out);

} // namespace remote
