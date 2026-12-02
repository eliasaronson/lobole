// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Attachment.h"
#include "ui/AppState.h"

// Joints and the attachment check in the app
// (docs/assemblies/README.md#joints-and-attachment).
//
// The joint session is the bearing session's shape: a tool window that opens
// asking for its picks -- a face on each of two occurrences -- with the kind
// as buttons and Add refused while the faces are apart.
namespace ui {

// The check on the active assembly (attach::Check over its flattened
// leaves), recorded for the panel's floating marks. Throws what Check
// throws: an unknown reference, or a ground `fixed` cannot settle.
attach::Report CheckActiveAttachment(AppState& state,
                                     const std::vector<attach::LeafRef>& ground,
                                     const std::vector<attach::LeafRef>& only);

// The panel's button: the check with the default ground, its refusal (when
// the ground is not one piece) kept as the summary rather than thrown.
void RunAttachmentCheck(AppState& state);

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
