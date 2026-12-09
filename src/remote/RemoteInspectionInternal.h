// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "remote/RpcParams.h"

class CommandStack;
class Document;
namespace ui {
struct AppState;
} // namespace ui

// Helpers the three inspection modules share (RemoteMeasure.cpp,
// RemoteContact.cpp, RemotePrintFit.cpp); defined in RemoteMeasure.cpp.
namespace remote {

// The part a design-intent edit (a tolerance, the print process) acts on:
// `part` when given, else the active part. Paired with CommandsFor, so the
// edit lands in THAT part's undo history.
Document& PartToEdit(ui::AppState& state, Document* active, const RpcParams& p,
                     const char* what);

// The undo history `part` keeps: the active tab's, or the one its slot
// holds while stashed.
CommandStack& CommandsFor(ui::AppState& state, const Document& part);

// The active part document, required by the part-tab-only inspection RPCs.
Document& RequirePartDoc(Document* doc, const char* what);

} // namespace remote
