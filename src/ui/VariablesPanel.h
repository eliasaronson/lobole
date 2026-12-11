// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "ui/AppState.h"

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace ui {

// One row or folded coordinate group (`_x`/`_y`/`_z` sharing a prefix and
// scope) displayed by the Variables panel.
struct FoldedVarEntry {
  bool isGroup = false;
  bool isProject = true;
  std::string prefix;
  int scalarIndex = -1;
  std::array<int, 3> axisIndices{-1, -1, -1};
};

// Groups `(name, isProject)` rows by scope + prefix before a trailing
// `_x`/`_y`/`_z` when at least two axes are present in that scope.
std::vector<FoldedVarEntry>
FoldCoordinateVariables(const std::vector<std::pair<std::string, bool>>& items);

// "Variables" panel: the document's parameter table (name / expression /
// value / comment). Add, edit, rename, and delete parameters; every change
// goes through the command stack (undoable) and regenerates the model, so
// editing a variable rebuilds the sketches and features that reference it.
void DrawVariablesPanel(AppState& state);

} // namespace ui
