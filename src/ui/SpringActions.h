// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// Springs and dampers in the app (docs/assemblies/README.md#springs): adding,
// changing and removing one, and keeping the part each writes in step with
// where its two ends stand. The law and the ends are core/Spring.h.

#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>
#include <vector>

class Document;

namespace equilibrium {
struct Result;
struct SampleRest;
} // namespace equilibrium

namespace ui {

struct AppState;

// The folder spring parts are filed in, beside the route parts'.
inline constexpr const char* kSpringsFolder = "Springs";

struct SpringSyncReport {
  int errored = 0; // springs left in error (an end gone, solid, ...)
  int written = 0; // spring parts rewritten
};

// Every spring of `asmDoc` (the assembly in slot `asmSlotId`) resolved
// where its occurrences now stand: its occurrence placed at end a, Z
// toward end b, and its part rewritten when its length moved by more than
// a nanometre. A spring whose ends do not resolve, or that is solid or past
// its maximum, is errored, naming why, and keeps its last good part. Never
// makes or deletes a tab. Called after every solve of the active assembly
// and after an undo or redo of it; an assembly with none costs a test.
SpringSyncReport SyncSprings(AppState& state, AssemblyDocument& asmDoc,
                             uint64_t asmSlotId);
// After an undo or redo: a spring the step brought back gets its part made
// again, one it took away has its part deleted.
void RestoreSpringParts(AppState& state, AssemblyDocument& asmDoc,
                        uint64_t asmSlotId);

// Why `s` cannot be made or set on the active assembly: its definition
// (spring::Refusal), an end that does not resolve or stands on a route's or
// a spring's own part, the two ends on one occurrence, or a length where it
// stands that is solid or past its maximum. "" when it can.
std::string SpringRefusal(AppState& state, const Spring& s);
// Each one undo step, refused as SpringRefusal says (0 / false, `error`).
uint64_t AddSpring(AppState& state, Spring s, std::string* error);
bool SetSpring(AppState& state, uint64_t id, Spring s, std::string* error);
bool RemoveSpring(AppState& state, uint64_t id, std::string* error);

// A spring from `a` to `b` with the GUI's defaults, derived from what it
// spans: free length the distance now, the mean coil a quarter of it, the
// wire an eighth of the coil, coils to a pitch of three wires, and the rate
// a coil of spring steel has (spring::CoilRateNPerMm). One undo step.
uint64_t MakeSpringBetween(AppState& state, const SpringEnd& a,
                           const SpringEnd& b, std::string* why);

// A torsion spring on mate `mateId` with the GUI's defaults, derived from
// what it acts on: free where the mate stands now, no preload, the mean coil
// half the smallest extent of the thinner of the two parts, the wire an
// eighth of the coil, five coils, and the rate a coil of spring steel has
// (spring::TorsionRateNmmPerRad). One undo step; 0 with `why` -- the mate
// does not turn about an axis, or neither side is a part to size it by.
uint64_t MakeTorsionSpringOn(AppState& state, uint64_t mateId,
                             std::string* why);

// What a BOM row orders it as: "coil spring, wire 2 mm, coil 16 mm,
// 8 coils, free 60 mm, 5 N/mm" (a table: "rate by table"); a damper's
// body, rod and damping.
std::string SpringDesignation(const Spring& s);
// "spring 'Return' (id 12) in assembly 'Lever'", "" for a part of its own.
std::string SpringOwnerLabel(const AppState& state, const Document& part);
const Spring* SpringOfPart(const AppState& state, const Document& part);
bool IsSpringPart(AppState& state, uint64_t partId);
// The spring whose part occurrence `occurrenceId` is, in the active assembly.
const Spring* SpringOfOccurrence(const AppState& state, uint64_t occurrenceId);
// Why an edit of `doc` (a spring's part) is refused: its save stamp moved
// past what the spring wrote. "" when it did not, or it is no spring's.
std::string SpringPartEditRefusal(const AppState& state, const Document* doc,
                                  uint64_t stampBefore);

// Where the active assembly comes to rest under its springs and `request`
// (docs/assemblies/README.md#the-rest-pose). With `leave`, it is left
// there: the rest written into its mates and solved, one undo step.
// Refusals throw std::runtime_error, worded, changing nothing.
equilibrium::Result
SettleSprings(AppState& state, const reactions::Request& request, bool leave);
// The same at every sample of motion study `studyId` (equilibrium::
// SettleOver); throws as SettleSprings does, and for a study that is not
// there.
std::vector<equilibrium::SampleRest>
SettleSpringsOver(AppState& state, const reactions::Request& request,
                  uint64_t studyId);

// While a motion run plays: a spring's occurrence drawn stretched along its
// axis between its two ends' played positions, so it follows the run
// without a rebuild. False when `o` is no spring's, or nothing plays.
bool SpringPlaybackWorld(const AppState& state, const Occurrence& o,
                         glm::dmat4& out);

// The length end to end that spring `s`'s part (`part`, as WriteSpringPart
// wrote it) is built at, read off its features; NaN for a torsion spring or
// a part not in the spring's shape. What a drawn stretch scales from.
double SpringPartLength(const Document& part, const Spring& s);

} // namespace ui
