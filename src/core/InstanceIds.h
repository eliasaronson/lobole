// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <cstdint>

// One process-wide counter of document instances -- a part (Document), an
// assembly, a CAM job -- each handed one when it is made, so a reopened or
// replaced document is a new instance even where its version counter starts
// again. Never reused: a revision guard comparing instances would otherwise
// be back to guessing (docs/scripting/rpc.md#the-revision-guard).
uint64_t NextDocumentInstanceId();
