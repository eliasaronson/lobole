// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Attachment.h"
#include "ui/AppState.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

// Joints and the attachment check in the app
// (docs/assemblies/README.md#joints-and-attachment).
//
// The joint session is the bearing session's shape: a tool window that opens
// asking for its picks -- a face on each of two occurrences -- with the kind
// as buttons and Add refused while the faces are apart.
namespace ui {

// The check on the active assembly (attach::Check over its flattened
// leaves), here and now, recorded for the panel's floating marks. Throws
// what Check throws: an unknown reference, or a ground `fixed` cannot
// settle. What a `batch` and the tests call; everything else runs it as a
// job (StartAttachmentJob).
attach::Report CheckActiveAttachment(AppState& state,
                                     const std::vector<attach::LeafRef>& ground,
                                     const std::vector<attach::LeafRef>& only);

// The check prepared on the frame for a worker: the active assembly's
// leaves with deep copies of their bodies (attach::Prepare), through the
// one cache every check shares, and the assembly's version then. Throws
// what Prepare throws (an unknown reference): a refused check starts no
// job.
struct AttachmentRun {
  std::shared_ptr<const attach::Input> input;
  uint64_t version = 0; // the assembly's, when prepared
};
AttachmentRun
PrepareActiveAttachment(AppState& state,
                        const std::vector<attach::LeafRef>& ground,
                        const std::vector<attach::LeafRef>& only);

// The check as a cancellable `attachment` job
// (docs/ui/long-operations.md#the-attachment-check): attach::Run on a
// worker, `done` on the main thread with the report, or the refusal
// (`error`; "cancelled" when it was). The marks are recorded for the
// version prepared before `done` is called. Returns the job's id.
using AttachmentDone = std::function<void(
    AppState&, const attach::Report* report, const std::string& error)>;
uint64_t StartAttachmentJob(AppState& state, AttachmentRun run,
                            AttachmentDone done);

// The panel's button: the check with the default ground, as a job; its
// refusal (when the ground is not one piece) kept as the summary rather
// than thrown. Nothing while one runs.
void RunAttachmentCheck(AppState& state);

// Lets go of what the checks kept (their bodies' copies, sources and
// answers): a project closing
// (docs/architecture.md#a-closed-project-is-let-go).
void ForgetAttachmentChecks();

// The marks the last check left are for the assembly as it was then.
[[nodiscard]] bool AttachmentMarksCurrent(const AppState& state);

// The weld and braze pieces of the active assembly, as leaf paths: what the
// BOM lists as weldments.
std::vector<std::vector<std::string>> ActiveWeldments(AppState& state);

// Joining two parts WHERE THEY TOUCH, with no face picked on a side: the
// face pairs attach::TouchingFaces finds between the two sides' parts (a
// face given on a side keeps the pairs on it, followed through later
// modifications). One pair, or one with most of the contact (four times the
// next's area), is chosen; `all` chooses each; several alike are refused
// with `alike` set, listing them in `why`. add_mate {joint} without a face and
// the Joint tool's "Where they touch" mode are this
// (docs/assemblies/README.md#joints-and-attachment).
struct TouchingPlan {
  std::vector<attach::Touching::Pair> chosen; // empty when refused
  std::string why;    // the refusal, without a caller's prefix
  bool alike = false; // refused for several pairs alike (`all` would join)
  size_t pairs = 0;   // the touching pairs found (on the faces given)
  std::string aPath, bPath;
};
TouchingPlan PlanJointWhereTouching(AppState& state, const Mate& asked,
                                    bool all);
// The plan's joint mates added, one undo step: `asked` with each chosen
// pair's faces, each AddJointMates'. Returns their ids, or empty with `why`.
std::vector<uint64_t> AddJointsWhereTouching(AppState& state, const Mate& asked,
                                             const TouchingPlan& plan,
                                             std::string* why = nullptr);
// Joint mates added (docs/assemblies/README.md#joints-and-attachment), one
// undo step and one solve: each `asked` (a mate with a joint and a face on
// each side) checked -- its sides in two top-level placements, its type one
// its kind may take -- and its pose derived from where the parts stand, so
// adding it moves nothing. The caller has checked its faces touch (the gap
// costs a flatten). Refused whole, with `why`, when one is refused.
// Returns their ids.
std::vector<uint64_t> AddJointMates(AppState& state, std::vector<Mate> asked,
                                    std::string* why);
// Why a mate cannot join `a` and `b` of the active assembly, or "": two
// sides in one top-level placement can place nothing there, and are
// authored in the sub-assembly's own document
// (docs/assemblies/README.md#joints-and-attachment).
std::string SamePlacementRefusal(const AppState& state, const Connector& a,
                                 const Connector& b);
// "a 3 'face2' with b 7 'face5' (about 120 mm2 in contact)".
std::string TouchingPairText(const attach::Touching::Pair& pair);

void OpenJointTool(AppState& state);
void CloseJointTool(AppState& state);
void ArmJointFace(AppState& state, bool second);
// Routed from SlotPickClicked for kJointToolSlot.
void JointFacePicked(AppState& state, const SelectionItem& item);
// Adds the picked joint; false (with tool.why set) when it is refused.
// Where they touch, `all` joins each pair of several alike.
bool AddJointFromTool(AppState& state, bool all = false);
void DrawJointToolWindow(AppState& state);

} // namespace ui
