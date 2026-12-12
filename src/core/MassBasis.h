// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <optional>
#include <string>
#include <string_view>

// Where a DECLARED mass came from
// (docs/inspect/README.md#where-a-number-came-from): a mass override, a part
// mass and a mass item each say what something weighs instead of its geometry
// and material, and each can say why that number is right. Unset is reported as
// unset, never as one of the three: a budget that read an unstated basis as
// "measured" would call an estimate a fact.
enum class MassBasis { Unset, Measured, Datasheet, Estimate };

// "measured" | "datasheet" | "estimate"; "unset" for Unset.
[[nodiscard]] const char* MassBasisName(MassBasis b);
// False for anything but measured, datasheet or estimate ("unset" too: a
// basis is cleared by leaving it out). The caller refuses it, naming
// MassBasisList().
[[nodiscard]] bool MassBasisFromString(std::string_view s, MassBasis& out);
std::string MassBasisList(); // "measured, datasheet, estimate"

// What a whole PART weighs, when that is known better than its bodies'
// materials say (docs/inspect/README.md#a-parts-mass): a bought part's
// datasheet mass, a part weighed on a scale. Shared among the part's
// weighed bodies by volume at every reading (Measure::MassOfBodies), so a
// body added later takes its share and the centre and the inertia follow
// the bodies; a body with a mass_g override of its own keeps it and is left
// out of the sharing. Either a stated `massG` or `fromSource` (the part
// source's catalogue_mass_g, read at every reading, so the mass and the
// purchase order cannot drift apart), never both. Held by the part
// document (Document::GetPartMass, saved as `part_mass`, vNEXT); drives no
// geometry and is out of the regen hash, as a mass override is.
struct PartMass {
  std::optional<double> massG;
  bool fromSource = false;
  MassBasis basis = MassBasis::Unset;
  std::string note;
  bool Any() const { return massG.has_value() || fromSource; }
  bool operator==(const PartMass&) const = default;
};
// "" when `m` is one a part may carry (one form, a positive finite mass,
// a basis or note only with a mass), else why not.
std::string PartMassRefusal(const PartMass& m);
