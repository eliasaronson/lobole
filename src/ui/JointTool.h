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

void OpenJointTool(AppState& state);
void CloseJointTool(AppState& state);
void ArmJointFace(AppState& state, bool second);
// Routed from SlotPickClicked for kJointToolSlot.
void JointFacePicked(AppState& state, const SelectionItem& item);
// Adds the picked joint; false (with tool.why set) when it is refused.
bool AddJointFromTool(AppState& state);
void DrawJointToolWindow(AppState& state);

} // namespace ui
