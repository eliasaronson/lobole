// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/FeatureTrial.h"

#include "core/Document.h"
#include "core/HeavyBuild.h"
#include "core/features/DeleteFaceFeature.h"
#include "core/features/DraftFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FilletFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/HolePatternFeature.h"
#include "core/features/MoveFaceFeature.h"
#include "core/features/OffsetFaceFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/ReplaceFaceFeature.h"
#include "core/features/RibFeature.h"
#include "core/features/ShellFeature.h"

namespace trial {

namespace {
bool IsDirectEdit(const Feature& f) {
  return dynamic_cast<const DeleteFaceFeature*>(&f) != nullptr ||
         dynamic_cast<const OffsetFaceFeature*>(&f) != nullptr ||
         dynamic_cast<const MoveFaceFeature*>(&f) != nullptr ||
         dynamic_cast<const ReplaceFaceFeature*>(&f) != nullptr;
}
} // namespace

// A direct edit (Delete/Offset/Move/Replace Face) whose own Execute fails;
// a Fillet, Chamfer or Shell whose size does not fit (refused with the size
// that does, its FitHint); a HolePattern, and a Hole on one -- a pattern on
// a face that is not flat, two holes on one centre, a thread the table
// lacks (docs/modeling/holes-and-threads.md#hole-patterns); a Draft whose
// builder left an invalid solid or one that crosses itself
// (docs/modeling/README.md#a-reshaping-feature-keeps-only-a-valid-solid); a
// Pattern -- linear, circular or a mirror -- whose copies do not fuse with
// their seed (a mirror of a coil across its own axis); a tapered Extrude
// and a Rib, whose size does not build (refused with the size that does).
bool TriedOnACopy(const Feature& f) {
  if (const auto* ho = dynamic_cast<const HoleFeature*>(&f))
    return ho->patternId != 0;
  if (const auto* ex = dynamic_cast<const ExtrudeFeature*>(&f))
    return ex->taperDeg != 0.0;
  return IsDirectEdit(f) || dynamic_cast<const FilletFeature*>(&f) != nullptr ||
         dynamic_cast<const ShellFeature*>(&f) != nullptr ||
         dynamic_cast<const DraftFeature*>(&f) != nullptr ||
         dynamic_cast<const RibFeature*>(&f) != nullptr ||
         dynamic_cast<const PatternFeature*>(&f) != nullptr ||
         dynamic_cast<const HolePatternFeature*>(&f) != nullptr;
}

Outcome RefusalOf(const Feature& asked, const Feature& built) {
  Outcome out;
  if (built.GetError().empty() || built.ErrorAfterEarlierFailure())
    return out;
  out.kind = Outcome::Kind::Refused;
  out.message = asked.TypeName() + " refused: " + built.GetError() +
                ". The document is unchanged";
  out.fit = built.GetFitHint();
  return out;
}

Outcome TryOnACopy(Document& doc, const Feature& f, std::optional<size_t> at) {
  Outcome out;
  if (!TriedOnACopy(f))
    return out;
  // Nothing is tried while the part is building: the copy would rebuild the
  // whole list inline.
  if (doc.BuildsOffFrame() && doc.HasUnbuilt())
    return out;
  const auto copy = Document::CopyWithGeometry(doc);
  // A heavy feature is not built here, on the frame: the copy stops at it,
  // as the part would, unless the heavy store already holds its build
  // (docs/ui/long-operations.md#heavy-features).
  copy->SetBuildsOffFrame(doc.BuildsOffFrame());
  std::unique_ptr<Feature> probe = f.Clone();
  size_t index = 0;
  if (at) {
    probe->SetId(doc.GetFeatures()[*at]->GetId());
    copy->ReplaceFeature(*at, std::move(probe));
    index = *at;
  } else {
    copy->AddFeature(std::move(probe));
    index = copy->FeatureCount() - 1;
  }
  // Adding or replacing it regenerated the copy; regenerating again ran a
  // failed edit -- which no cache holds -- a second time.
  const Feature* built = copy->GetFeatures()[index].get();
  // A later heavy feature the copy stopped at is the commit's to build; the
  // feature itself has been tried.
  if (const heavy::Request* pending = copy->PendingBuild();
      pending != nullptr && pending->featureId == built->GetId()) {
    out.kind = Outcome::Kind::Heavy;
    // The job builds the feature alone, on a copy of what it reads: what
    // follows it is the commit's to build.
    out.heavy = copy->SnapshotRest(/*featureOnly=*/true);
    return out;
  }
  if (Outcome no = RefusalOf(f, *built); no.kind == Outcome::Kind::Refused)
    return no;
  // Built: the document takes the copy's evaluation instead of building the
  // feature a second time when it is committed.
  doc.AdoptEvaluations(*copy);
  out.kind = Outcome::Kind::Built;
  return out;
}

} // namespace trial
