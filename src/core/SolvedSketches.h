// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/features/SketchFeature.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

class Document;

// Where the sketches an edit of a variable moved stood before it, for its
// undo to put back (docs/variables/README.md#undo). A sketch is solved from
// where it stands, so what its dimensions leave free does not come back when
// a value is set back: undone by the value alone, the sketch stood elsewhere
// and the part was rebuilt from it.
struct SolvedSketches {
  struct Sketch {
    uint64_t id = 0;
    std::vector<sketch::Entity> before;
    // Where the edit left it; empty until Settle.
    std::vector<sketch::Entity> after;
  };
  std::vector<Sketch> sketches;
  // `after` is known (Settle ran).
  bool settled = false;

  // Every sketch of `doc`, as it stands: taken before the edit.
  static SolvedSketches Before(const Document& doc);
  // The edit has regenerated `doc`: keeps the sketches it moved, and where
  // to. Not inside a BulkEdit, where they have yet to move.
  void Settle(const Document& doc);
  // The redo's, for an undo's.
  SolvedSketches Reversed() const;
  // Puts them back; the undo that calls this regenerates. A sketch edited
  // since the edit left it is not touched, and one whose edit never settled
  // only when nothing can have been edited since (`lastEdit`: a command
  // undone in its stack's order).
  void PutBack(Document& doc, bool lastEdit) const;
  size_t HeldBytes() const;
};
