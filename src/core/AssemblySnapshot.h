// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// An assembly as an undo step holds it (docs/ui/README.md#how-far-undo-goes):
// the whole document, with every occurrence and mate that is the same as in
// the step before held once between them. On a car of 2000 occurrences a
// set_mate moves a few dozen, and a copy of all of them was 1.4 MB a step.

#include "core/Occurrence.h"

#include <cstddef>
#include <memory>
#include <vector>

class AssemblySnapshot {
public:
  AssemblySnapshot() = default;
  // `doc` as it stands, sharing with `previous` (the step beside it, null for
  // none). `doc` is not changed: its two long lists are set aside while the
  // rest of it is copied, and put back.
  AssemblySnapshot(AssemblyDocument& doc, const AssemblySnapshot* previous);

  AssemblyDocument Restore() const;

  // About what dropping this step gives back while `next`, the step after
  // it, stays: what it holds that `next` does not. Null: all it holds.
  size_t BytesBeside(const AssemblySnapshot* next) const;

private:
  std::shared_ptr<const AssemblyDocument> m_rest; // its two lists empty
  std::vector<std::shared_ptr<const Occurrence>> m_occurrences;
  std::vector<std::shared_ptr<const Mate>> m_mates;
};
