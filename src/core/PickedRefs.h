// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// The references a feature checks the pick count of
// (docs/modeling/toponaming.md#pick-counts), reached without knowing the
// feature's type: what the RPC records a count on and the error row's
// re-pick writes. Implemented in core/PickCounts.cpp.

#include "core/ElementMap.h"

#include <vector>

class Feature;
struct RepickHint;

// A Fillet's or Chamfer's, an Edge Flange's or a Hem's edges; a Draft's,
// Delete Face's, Move Face's or Offset Face's faces; a Shell's open faces
// (`list`); a Thread's face (`single`). Both null for any other feature.
struct PickedRefs {
  std::vector<ElementRef>* list = nullptr;
  ElementRef* single = nullptr;
};
PickedRefs PickedRefsOf(Feature& feature);

// The re-pick a pick-count error offers, applied: the checked refs become
// `hint.refs`. False, nothing changed, when they do not fit the feature (a
// Thread's one face offered two).
bool ApplyRepick(Feature& feature, const RepickHint& hint);
