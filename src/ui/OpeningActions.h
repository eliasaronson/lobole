// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Openings in the app (docs/assemblies/routing.md#openings): adding,
// changing and removing one, and keeping the Opening feature each panel
// part holds in step with the assembly. The solve itself is core/Opening.h;
// this is where its outlines become a feature of the panel's part.

#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <atomic>
#include <map>
#include <memory>

#include <cstdint>
#include <set>
#include <string>
#include <vector>

class Document;

namespace ui {

struct AppState;

// What SyncOpenings did, for the answer of the call that caused it.
struct OpeningSyncReport {
  int errored = 0; // openings left in error
  int written = 0; // panel parts rewritten
};

// Every opening of `asmDoc` (the assembly in slot `asmSlotId`) solved where
// things now stand, after the routes: one whose key moved is solved again,
// and the Opening feature of its panel body rewritten when its outlines
// differ from what the part holds (at 0.01 mm), so a solve that moves
// nothing regenerates nothing. An opening that does not solve is errored,
// naming why, and the feature keeps its last outline. A feature the
// assembly no longer has an opening for is taken out of its part. Called by
// SyncRoutes, which every solve of an assembly ends with.
OpeningSyncReport SyncOpenings(AppState& state, AssemblyDocument& asmDoc,
                               uint64_t asmSlotId);

// Why `o` cannot be added or set in the active assembly as it stands
// (nothing through it, no clearance, a panel that is not a placed part, a
// part of several bodies with none named, something that does not cross),
// solved on copies: "" when it can.
std::string OpeningRefusal(AppState& state, const Opening& o);

// Adds `o` to the active assembly: one undo step, solved and written into
// its panel. Refused (0, `error` filled) when it does not solve here.
uint64_t AddOpening(AppState& state, Opening o, std::string* error);
// Replaces opening `id`'s definition. Refused, changing nothing, as AddOpening.
bool SetOpening(AppState& state, uint64_t id, Opening o, std::string* error);
// Removes opening `id`; its cut leaves the panel's feature (the feature with
// it, when it held nothing else).
bool RemoveOpening(AppState& state, uint64_t id, std::string* error);

// Each route's live run while a drag moves it (ui/RouteLive.h): its
// branches' centrelines, by route id.
using LiveRouteLines = std::map<uint64_t, std::vector<std::vector<glm::dvec3>>>;

// The outlines `o` would cut where things stand -- each route in `live`
// taken as running there -- one closed polyline per crossing, in the
// assembly's frame, unmerged and written nowhere: what the Opening tool and
// a route drag draw (docs/assemblies/routing.md#openings-in-the-gui). Over a
// study, the pose things stand in only. "" or why it does not solve.
std::string PreviewOpening(AppState& state, const Opening& o,
                           const LiveRouteLines& live,
                           std::vector<std::vector<glm::dvec3>>& loops);

// Makes `o`'s report when its last solve was skipped (an open whose panel
// already held what it would write) and the caller needs it (list_openings),
// and from the same solve that of every other opening of its body without one.
void EnsureOpeningReport(AppState& state, AssemblyDocument& asmDoc,
                         uint64_t asmSlotId, Opening& o);

// The part slots an assembly's openings read: each panel's part and every
// part placed by an occurrence one passes through (RouteInputParts adds
// these and their tied occurrences' parts).
[[nodiscard]] std::set<uint64_t>
OpeningOccurrences(const AssemblyDocument& asmDoc);

// The fit rows of route `r` at the grommets seated in openings it passes
// (docs/assemblies/routing.md#allowance-and-the-grommet): its run's
// diameter against each grommet's bore_mm, as a stop's fit row reads it,
// from the openings' last solves.
[[nodiscard]] std::vector<route::Check>
OpeningFitChecks(const AssemblyDocument& asmDoc, const Route& r);

// ---- Opening solves off the frame
// (docs/assemblies/routing.md#route-edits-off-the-frame)
//
// Each opening's solve is kept by what it reads (its key and its panel's
// history before the cut), so an undo, a redo or a sync that moved nothing
// solves nothing. While a route edit's trial runs (StartRouteEdit), a solve
// no store holds is noted instead of made, on copies of its shapes; the
// route_edit job makes them, and the edit made again where it lands finds
// them.
struct OpeningAsks;
void BeginOpeningTrial();
// What the trial noted; null when nothing.
[[nodiscard]] std::shared_ptr<OpeningAsks> EndOpeningTrial();
[[nodiscard]] size_t OpeningAskCount(const OpeningAsks& asks);
// On the job's worker.
void SolveOpeningAsks(OpeningAsks& asks, const std::atomic<bool>& cancel);
// On the main thread, as the job lands.
void FileOpeningAsks(const OpeningAsks& asks);
// Openings solved (opening::Build) and gaps measured on the calling thread
// so far; tests.
[[nodiscard]] size_t OpeningWorkOnThisThread();
// Drops every kept solve and gap; tests.
void ForgetOpeningSolves();

// The assemblies (slot ids) whose openings `doc` holds a feature of.
[[nodiscard]] std::vector<uint64_t> OpeningAssembliesOf(const Document& doc);

// A digest of `doc`'s Opening features, ids and content: what the edit
// refusal compares before and after a call.
[[nodiscard]] uint64_t OpeningFeaturesDigest(const Document& doc);

// "" unless a call changed `doc`'s Opening features (`digestBefore` was
// theirs before it) and the change is not the assembly's own write: then
// the refusal, naming the opening(s) and the assembly to edit instead
// (docs/assemblies/routing.md#the-opening-feature).
[[nodiscard]] std::string OpeningEditRefusal(const AppState& state,
                                             const Document* doc,
                                             uint64_t digestBefore);

} // namespace ui
