// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <optional>
#include <string>
#include <vector>

// Worm-drive hose clamps, DIN 3017-1 form A (docs/parts/README.md#hose-clamps):
// the vendored table `assets/parts/din3017_1.csv`, typed from the standard's
// Tabellen 3 to 5.
//
// A FIXED SCOPE like every vendored table: a clamp is bought by its
// clamping range and band width ("20-32x9"), and a range or band the table
// does not carry is refused naming the nearest, never interpolated.
namespace parts {

struct HoseClampRow {
  std::string size;   // "20-32x9": Spannbereich x Bandbreite
  double dMin = 0.0;  // the smallest diameter it clamps
  double dMax = 0.0;  // the largest
  double b1 = 0.0;    // band width
  double s1Min = 0.0; // band thickness, the standard's range
  double s1Max = 0.0;
  double b2 = 0.0;   // housing width, max
  double h1 = 0.0;   // housing height, max
  double s2 = 0.0;   // worm-screw hex across flats
  double adNm = 0.0; // installation torque, max
  double pdNm = 0.0; // proof torque, max
};

// Every row, smallest range first within each band; null with `why` naming
// the path looked in when the data did not stage.
[[nodiscard]] const std::vector<HoseClampRow>* HoseClamps(std::string* why);

// The row for a designation's size ("20-32x9", or with the form, "A 20-32x9"),
// or null with `why` naming the nearest carried and then all of them.
[[nodiscard]] const HoseClampRow* FindHoseClamp(const std::string& size,
                                                std::string* why);

// The clamp for a hose of outside diameter `odMm`: of the band `bandMm`
// (unset: the narrowest band the table carries for that diameter), the
// range with the smallest upper end that holds it. Null with `why` when no
// range holds it (naming the nearest) or the band is not one the table has.
[[nodiscard]] const HoseClampRow*
HoseClampFor(double odMm, std::optional<double> bandMm, std::string* why);

// "DIN 3017 A 20-32x9": the part's name.
[[nodiscard]] std::string HoseClampDesignation(const HoseClampRow& r);

// The bands the table carries, "9, 13".
[[nodiscard]] std::string KnownHoseClampBands();

} // namespace parts
