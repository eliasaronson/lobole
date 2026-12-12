// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/MassBasis.h"

#include <cmath>

const char* MassBasisName(MassBasis b) {
  switch (b) {
  case MassBasis::Measured:
    return "measured";
  case MassBasis::Datasheet:
    return "datasheet";
  case MassBasis::Estimate:
    return "estimate";
  case MassBasis::Unset:
    break;
  }
  return "unset";
}

bool MassBasisFromString(std::string_view s, MassBasis& out) {
  for (MassBasis b :
       {MassBasis::Measured, MassBasis::Datasheet, MassBasis::Estimate})
    if (s == MassBasisName(b)) {
      out = b;
      return true;
    }
  return false;
}

std::string MassBasisList() { return "measured, datasheet, estimate"; }

std::string PartMassRefusal(const PartMass& m) {
  if (m.massG && m.fromSource)
    return "a part mass is a mass_g OR from_source, not both: a stated mass, "
           "or the catalogue mass its source gives";
  if (m.massG && (!std::isfinite(*m.massG) || *m.massG <= 0.0))
    return "mass_g must be a positive number (grams), got " +
           std::to_string(*m.massG);
  if (!m.Any() && (m.basis != MassBasis::Unset || !m.note.empty()))
    return "a basis or a note says where a part's mass came from: give "
           "mass_g or from_source with it";
  return {};
}
