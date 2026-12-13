// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// An assembly's reaction cases solved in the app
// (docs/assemblies/README.md#reaction-cases): where the assembly stands now,
// or at a sample of its motion study's stored run when that run is current,
// with its mass properties when the case weighs anything. What
// mate_reactions {case}, a study's mate_reaction load, a mate_reaction
// requirement and the panel read.

#include "core/MateReactions.h"
#include "core/fem/SimStudy.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class AssemblyDocument;
struct PrimVertex;
struct ReactionCase;

namespace ui {

struct AppState;

// Case `c` of `asmDoc` solved: null with `why` when it is refused (the
// refusal's own words). Memoised per process on the project's content
// (remote::ContentStamp), the assembly and the case as it reads, and the
// motion run it stands in, so a frame that reads a case twice solves it
// once and an edit anywhere solves it again.
std::shared_ptr<const reactions::SolvedCase>
SolvedReactionCase(AppState& state, const AssemblyDocument& asmDoc,
                   const ReactionCase& c, std::string* why);

// The current stored run of motion study `studyId` of `asmDoc`: null when
// it has none or its inputs moved since it ran.
const motion::Result* CurrentMotionRun(AppState& state,
                                       const AssemblyDocument& asmDoc,
                                       uint64_t studyId);

// What reaction case `ref.reactionCase` of the assembly tab `ref.assembly`
// puts on part `partId` through `ref.mate`
// (docs/simulation/README.md#a-load-from-a-reaction-case): the side that
// places that part (or `ref.side`), its wrench in the part's coordinates
// and its connector face. Refused, with the reason in `error`: an assembly,
// case or mate that is gone, a case that does not solve, a mate that does
// not touch the part or touches it on both sides with no side named, a mate
// between two fixed occurrences, which the statics cannot know.
fem::ReactionOnPart ReactionOnPartFor(AppState& state,
                                      const fem::Load::ReactionRef& ref,
                                      uint64_t partId);

// What reads reaction case `caseId` of the active assembly: each study load
// of a simulation that names it, as "<simulation> / <study>". A case read
// is not removed (remove_reaction_case and the panel refuse, naming them),
// so a run never finds its load's source gone.
std::vector<std::string> ReactionCaseReaders(AppState& state, uint64_t caseId);

// The reaction case the Model panel shows (docs/assemblies/README.md
// #reaction-cases-in-the-gui): its id in the active assembly, 0 for none.
// Kept with the assembly it was chosen in, so another tab shows none.
uint64_t ShownReactionCase(const AppState& state);
void ShowReactionCase(AppState& state, uint64_t caseId);

// The shown case's force at each mate it solves for, an arrow at the joint
// point along what a puts on b, the largest a fixed share of the view: the
// overlay the study loads use, on top of the parts. Nothing when no case is
// shown or it does not solve. Returns how many arrows it drew.
size_t AppendReactionCaseArrows(AppState& state, std::vector<PrimVertex>& out);

} // namespace ui
