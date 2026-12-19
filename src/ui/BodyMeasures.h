// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A part's per-body measures taken off the frame
// (docs/ui/long-operations.md#body-measures).
//
// Three numbers are asked of every body of a part, each memoized on the
// shape: its tight box and its volume (the digest every mutating RPC answers
// with, get_state's boxes) and its input digest (what a save writes beside
// the body). Each is a fraction of a second at most, so taking it on the
// frame when it is asked is right for a part of tens of bodies. A part
// imported from a whole car has 4096: the open's answer held the frame
// 40 s for the volumes and boxes, and the first save 12 s for the digests.
//
// So a caller about to ask for many at once starts this job instead: each
// body missing a measure is deep-copied (CADShape::DetachedUnlocated) and
// measured on parallel::For workers -- the frame may mesh the document's
// shape meanwhile, which writes to it -- and the landing files every answer
// in its memo under the document's shape, on the main thread. The numbers are
// the same bits the frame would have computed: a deep copy is the same
// geometry.

#include <atomic>
#include <cstddef>
#include <memory>
#include <vector>

class CADShape;
class Document;

namespace ui {

struct AppState;

enum BodyMeasure : unsigned {
  kMeasureTightBox = 1u,
  kMeasureVolume = 2u,
  kMeasureDigest = 4u,
};

// Fewer bodies missing than this are measured where they are asked, as
// before: a job, its copies and a wait cost more than a few bodies do.
inline constexpr size_t kBodyMeasuresMinBodies = 64;

// The solid bodies of `doc` (each shape once) missing any of `what`.
[[nodiscard]] std::vector<CADShape> BodiesMissingMeasures(const Document& doc,
                                                          unsigned what);

// Starts a `body-measures` job over the bodies of `doc` missing any of
// `what`, when at least `minMissing` are. Returns a flag the landing sets
// (also when the job fails or is cancelled: what it did not file is taken
// where it is next asked), or null when nothing was started.
std::shared_ptr<const std::atomic<bool>>
StartBodyMeasures(AppState& state, const Document& doc, unsigned what,
                  size_t minMissing = kBodyMeasuresMinBodies);

// How many body measures the jobs have filed, ever: what a test reads.
[[nodiscard]] size_t BodyMeasuresFiled();

} // namespace ui
