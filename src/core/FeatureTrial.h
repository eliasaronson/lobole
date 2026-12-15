// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A feature tried on a copy of its part before it is committed
// (docs/scripting/rpc.md#a-refused-call-changes-nothing): a direct edit, a
// Fillet, Chamfer, Shell, Draft or Pattern (a mirror too), a HolePattern or
// a Hole on one whose own build fails is refused with its error, the
// document unchanged, where it would be committed as a broken feature.
// add_feature and modify_feature try every such feature (remote
// RefuseFailingDirectEdit); a GUI tool session's Accept refuses the same ones
// (ui::AcceptPendingFeature), its preview being the trial. One rule, so the two
// refuse the same things in the same words.

#include "core/Feature.h"

#include <memory>
#include <optional>
#include <string>

class Document;

namespace heavy {
struct Request;
}

namespace trial {

// The features add_feature and modify_feature try on a copy.
[[nodiscard]] bool TriedOnACopy(const Feature& f);

struct Outcome {
  enum class Kind {
    NotTried, // not one of TriedOnACopy's, or the part is still building
    Built,    // built: the document has the copy's evaluation to reuse
    Refused,  // its own build failed: `message`, the document unchanged
    Heavy,    // the copy stopped at it, a heavy feature: `heavy` builds it
  };
  Kind kind = Kind::NotTried;
  // "<Type> refused: <its error>. The document is unchanged"
  std::string message;
  // A size that does not fit, and the one that does (a blend's, a shell's).
  std::optional<FitHint> fit;
  std::shared_ptr<heavy::Request> heavy;
};

// The refusal of `asked` once built as `built` (the copy's feature, or a
// preview's, which is built off the undo stack the same way): Refused when
// its own build failed, else NotTried. Not for an error that is an earlier
// feature's consequence.
[[nodiscard]] Outcome RefusalOf(const Feature& asked, const Feature& built);

// `f` built on a copy of `doc` (Document::CopyWithGeometry: only it and the
// features after it run), replacing the feature at `at`, else appended. On
// Built the document takes the copy's evaluation (AdoptEvaluations), so the
// commit that follows hits the regen cache instead of building it again.
// Nothing is tried while the part has unbuilt features off the frame.
[[nodiscard]] Outcome TryOnACopy(Document& doc, const Feature& f,
                                 std::optional<size_t> at);

} // namespace trial
