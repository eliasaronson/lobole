// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblySolve.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class Document;
class HolePatternFeature;

// Pattern mates (docs/assemblies/README.md#pattern-mates): a mate whose two
// connectors stand on HolePatterns (ConnectorAnchor::patternId) places a part
// by its holes. It is an ordinary fastened, flipped mate of the two joint
// frames; what is its own is the comparison of the two layouts, which the
// add_mate refusal, the solve's check after write-back
// (docs/assemblies/solver.md#pattern-mates) and the Fasten by pattern tool
// all make through ComparePatterns.
namespace assembly {

// How far a hole may be from its partner, in the joint frames, for two
// layouts to line up.
inline constexpr double kPatternAlignMm = 0.05;

// A connector's pattern as its occurrence places it: the part as modelled,
// the feature, and what the walk down `innerPath` found -- the leaf's
// transform in the top-level occurrence's space and the parity of the
// mirrors on its path.
struct PlacedPatternSide {
  const Document* part = nullptr;
  const HolePatternFeature* pattern = nullptr;
  uint64_t partId = 0; // the leaf's part (a slot id)
  glm::dmat4 innerXf{1.0};
  bool mirrored = false;
  std::string label; // "Panel/Tab holes": the occurrence path and the pattern
};

// The pattern `c.anchor.patternId` names, resolved as ConnectorLocalFrame
// resolves a frame. Fails (nullopt, `whyNot` saying it) on a missing
// occurrence or part, a sub-assembly with no path into it, an id that is no
// HolePattern of the part (naming those there are), and a pattern that is
// suppressed or did not regenerate.
std::optional<PlacedPatternSide>
ResolveConnectorPattern(const Connector& c, const AssemblyDocument& asmDoc,
                        const PartResolver& partById,
                        const AssemblyResolver& asmById,
                        std::string* whyNot = nullptr);

// A point of a part as modelled where its leaf's geometry puts it: on the
// mirror image when the leaf is mirrored (hand::Reflection), else itself --
// a hole of a pattern, as a mirrored part's bore stands.
glm::dvec3 HandedPoint(const glm::dvec3& p, bool mirrored);

// The side's joint frame in its top-level occurrence's space: what a pattern
// connector's frame is.
glm::dmat4 PlacedJointFrame(const PlacedPatternSide& side);

// Each hole (id, [u, v]) in the side's joint frame AS PLACED: a mirrored
// leaf's frame is the mirror image made proper (hand::MirroredFrame), which
// negates u.
std::vector<std::pair<uint32_t, glm::dvec2>>
PlacedHoles(const PlacedPatternSide& side);

// Two layouts compared as a pattern mate stands them: b's joint frame on a's
// turned over about X (fastened, flipped, rotation 0), so b's hole [u, v]
// lands on a's [u, -v]. Closed form; independent of where anything is.
struct PatternComparison {
  bool ok = false; // every hole within kPatternAlignMm of its partner
  size_t holesA = 0, holesB = 0;
  // One pattern is a copy of the other: holes pair by id, else by nearest.
  bool linked = false;
  // The worst hole (its id on side a; b's when only b has it) and its
  // distance; infinite when a hole has no partner.
  uint32_t worstHole = 0;
  double worstMm = 0.0;
  // A copy whose snapshot is behind its source: "'Panel/Tab holes' is
  // behind 'Tabs/Panel L'". Empty otherwise.
  std::string behind;
  // What is wrong, without a prefix: "hole 3 is 1.20 mm off", "'A' has 3
  // holes and 'B' 4", "hole 2 of 'A' has no partner in 'B'". Empty when ok.
  std::string text;
};
PatternComparison ComparePatterns(const PlacedPatternSide& a,
                                  const PlacedPatternSide& b);

// Whether `m` is a pattern mate: a pattern on both sides.
[[nodiscard]] bool IsPatternMate(const Mate& m);

// The check after write-back (docs/assemblies/solver.md#pattern-mates):
// each pattern mate whose connectors resolved has its layouts compared
// again, and one that does not line up carries `holes do not line up: ...`
// as its error and the worst distance as `misalignedMm`. The placement
// stands. Returns how many mates it errored. Called by Solve.
int CheckPatternMates(AssemblyDocument& asmDoc, const PartResolver& partById,
                      const AssemblyResolver& asmById,
                      const std::vector<bool>& usable);

} // namespace assembly
