// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/ElementMap.h"
#include "core/ExprValue.h"

#include <cstdint>
#include <string>
#include <vector>

// Geometric tolerancing (ISO 1101, ISO 5459): the symbols, the frame and
// the rules on what a frame may carry. A drawing's `datum` and `fcf` notes
// use them (docs/drawings/README.md#feature-control-frames), and so does the
// part itself: its datum features and geometric tolerances
// (docs/tolerances/README.md#geometric-tolerances), which a STEP export
// writes as semantic PMI (docs/interchange/README.md#pmi).

// The ISO 1101 geometric characteristics (ASME Y14.5 draws the same
// symbols). Which take a datum, a Ø zone or a material modifier is
// GeoSymbolRules' answer.
enum class GeoSymbol {
  Straightness,
  Flatness,
  Circularity,
  Cylindricity,
  ProfileLine,
  ProfileSurface,
  Parallelism,
  Perpendicularity,
  Angularity,
  Position,
  Coaxiality,
  Symmetry,
  CircularRunout,
  TotalRunout
};

// A material condition on the tolerance: maximum (M) or least (L).
enum class MaterialModifier { None, Mmc, Lmc };

struct FeatureControlFrame {
  GeoSymbol symbol = GeoSymbol::Position;
  ExprValue tolerance{0.0};  // model mm, the zone's width or diameter
  bool diameterZone = false; // Ø: a cylindrical zone
  MaterialModifier modifier = MaterialModifier::None;
  // Datum letters, primary first: on a drawing each names a `datum` note on
  // the sheet, on a part one of the part's datum features.
  std::vector<std::string> datums;
};

const char* GeoSymbolToString(GeoSymbol s);
[[nodiscard]] bool GeoSymbolFromString(const std::string& s, GeoSymbol& out);
[[nodiscard]] std::string UnknownGeoSymbol(const std::string& given);
const char* MaterialModifierToString(MaterialModifier m);
[[nodiscard]] bool MaterialModifierFromString(const std::string& s,
                                              MaterialModifier& out);
[[nodiscard]] std::string UnknownMaterialModifier(const std::string& given);
// What a frame may carry, by its symbol (ISO 1101): whether a datum is
// required, allowed or refused, and whether a Ø zone or a material modifier
// means anything for it.
struct GeoSymbolRule {
  enum class Datums { None, Optional, Required } datums = Datums::Optional;
  bool diameterZone = false;
  bool modifier = false;
};
[[nodiscard]] GeoSymbolRule GeoSymbolRules(GeoSymbol s);
// Empty when `fcf` is a frame ISO 1101 can write; else why not, naming
// what the symbol does take. Datum letters are checked for shape here
// (one capital, not I, O or Q); whether the sheet or the part HAS them is
// the owner's question.
[[nodiscard]] std::string ValidateFcf(const FeatureControlFrame& fcf);
// Empty when `letter` can name a datum feature: one capital letter, not I,
// O or Q (ISO 5459 leaves those out: they read as 1, 0 and 0).
[[nodiscard]] std::string ValidateDatumLetter(const std::string& letter);

// A datum feature of the part: one face carrying a letter, once per part.
// Called a datum FEATURE throughout, since "datum" already names the
// reference planes and axes a sketch is placed on.
struct DatumFeature {
  uint64_t id = 0; // document-unique, from the shared id counter
  std::string letter;
  ElementRef ref; // the face
};

// A feature control frame on one or more faces of the part (a position on a
// pattern of bores is one frame on all of them). Every datum letter it names
// is one of the part's datum features.
struct GeometricTolerance {
  uint64_t id = 0; // document-unique, from the shared id counter
  std::vector<ElementRef> refs;
  FeatureControlFrame fcf;
};
