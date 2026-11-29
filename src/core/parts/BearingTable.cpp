// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/parts/BearingTable.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <string>
#include <utility>

namespace parts {

namespace {

// ISO 15:2017, "Rolling bearings — Radial bearings — Boundary dimensions,
// general plan", the tables for diameter series 8 (618), 9 (619), 0 (60),
// 2 (62) and 3 (63) at width series 1 / dimension series 18, 19, 10, 02 and
// 03 — the columns d, D, B and r_s min. Bores 3 to 100 mm.
//
// From 35 mm every row was checked against SKF's "Rolling bearings", PUB
// BU/P1 17000/1 EN (2018), table 1.1, pp. 274-293, and SKF's product pages
// (2026): d, D and B agree on every row. r_s min agrees but for four, where
// SKF's print reads larger than its own r_a max on the same row (61815 and
// 61816 1.3, 61817 and 61915 1.9) and the 61815's corrected product page
// and Schaeffler's 61815-Y datasheet give 0.6: the ISO 15 value is kept. The
// small-bore designations follow the usual numbering: a bore under 10 mm is
// written out (608, 618/4), 00 is 10 mm, 01 is 12, 02 is 15, 03 is 17, and from
// 04 the bore is five times the code.
//
// Cross-checked where a second source exists: bd_warehouse's
// single_row_deep_groove_ball_bearing_parameters.csv (the SKF catalogue,
// which follows ISO 15, for bores to 10 mm) and BOSL2's ball_bearing_info
// (d, D, B for 608 and the 6000/6200/6300 rows).
//
// A size is present only where the series is made in it: there is no 603 or
// 633 here, and asking for one is refused naming what is.
const std::vector<BearingRow> kRows = {
    // Dimension series 18
    {"618/3", "618", 3, 7, 2, 0.1},
    {"618/4", "618", 4, 9, 2.5, 0.1},
    {"618/5", "618", 5, 11, 3, 0.15},
    {"618/6", "618", 6, 13, 3.5, 0.15},
    {"618/7", "618", 7, 14, 3.5, 0.15},
    {"618/8", "618", 8, 16, 4, 0.2},
    {"618/9", "618", 9, 17, 4, 0.2},
    {"61800", "618", 10, 19, 5, 0.3},
    {"61801", "618", 12, 21, 5, 0.3},
    {"61802", "618", 15, 24, 5, 0.3},
    {"61803", "618", 17, 26, 5, 0.3},
    {"61804", "618", 20, 32, 7, 0.3},
    {"61805", "618", 25, 37, 7, 0.3},
    {"61806", "618", 30, 42, 7, 0.3},
    {"61807", "618", 35, 47, 7, 0.3},
    {"61808", "618", 40, 52, 7, 0.3},
    {"61809", "618", 45, 58, 7, 0.3},
    {"61810", "618", 50, 65, 7, 0.3},
    {"61811", "618", 55, 72, 9, 0.3},
    {"61812", "618", 60, 78, 10, 0.3},
    {"61813", "618", 65, 85, 10, 0.6},
    {"61814", "618", 70, 90, 10, 0.6},
    {"61815", "618", 75, 95, 10, 0.6},
    {"61816", "618", 80, 100, 10, 0.6},
    {"61817", "618", 85, 110, 13, 1},
    {"61818", "618", 90, 115, 13, 1},
    {"61819", "618", 95, 120, 13, 1},
    {"61820", "618", 100, 125, 13, 1},
    // Dimension series 19
    {"619/3", "619", 3, 8, 3, 0.15},
    {"619/4", "619", 4, 11, 4, 0.15},
    {"619/5", "619", 5, 13, 4, 0.2},
    {"619/6", "619", 6, 15, 5, 0.2},
    {"619/7", "619", 7, 17, 5, 0.3},
    {"619/8", "619", 8, 19, 6, 0.3},
    {"619/9", "619", 9, 20, 6, 0.3},
    {"61900", "619", 10, 22, 6, 0.3},
    {"61901", "619", 12, 24, 6, 0.3},
    {"61902", "619", 15, 28, 7, 0.3},
    {"61903", "619", 17, 30, 7, 0.3},
    {"61904", "619", 20, 37, 9, 0.3},
    {"61905", "619", 25, 42, 9, 0.3},
    {"61906", "619", 30, 47, 9, 0.3},
    {"61907", "619", 35, 55, 10, 0.6},
    {"61908", "619", 40, 62, 12, 0.6},
    {"61909", "619", 45, 68, 12, 0.6},
    {"61910", "619", 50, 72, 12, 0.6},
    {"61911", "619", 55, 80, 13, 1},
    {"61912", "619", 60, 85, 13, 1},
    {"61913", "619", 65, 90, 13, 1},
    {"61914", "619", 70, 100, 16, 1},
    {"61915", "619", 75, 105, 16, 1},
    {"61916", "619", 80, 110, 16, 1},
    {"61917", "619", 85, 120, 18, 1.1},
    {"61918", "619", 90, 125, 18, 1.1},
    {"61919", "619", 95, 130, 18, 1.1},
    {"61920", "619", 100, 140, 20, 1.1},
    // Dimension series 10
    {"604", "60", 4, 12, 4, 0.2},
    {"605", "60", 5, 14, 5, 0.2},
    {"606", "60", 6, 17, 6, 0.3},
    {"607", "60", 7, 19, 6, 0.3},
    {"608", "60", 8, 22, 7, 0.3},
    {"609", "60", 9, 24, 7, 0.3},
    {"6000", "60", 10, 26, 8, 0.3},
    {"6001", "60", 12, 28, 8, 0.3},
    {"6002", "60", 15, 32, 9, 0.3},
    {"6003", "60", 17, 35, 10, 0.3},
    {"6004", "60", 20, 42, 12, 0.6},
    {"6005", "60", 25, 47, 12, 0.6},
    {"6006", "60", 30, 55, 13, 1.0},
    {"6007", "60", 35, 62, 14, 1},
    {"6008", "60", 40, 68, 15, 1},
    {"6009", "60", 45, 75, 16, 1},
    {"6010", "60", 50, 80, 16, 1},
    {"6011", "60", 55, 90, 18, 1.1},
    {"6012", "60", 60, 95, 18, 1.1},
    {"6013", "60", 65, 100, 18, 1.1},
    {"6014", "60", 70, 110, 20, 1.1},
    {"6015", "60", 75, 115, 20, 1.1},
    {"6016", "60", 80, 125, 22, 1.1},
    {"6017", "60", 85, 130, 22, 1.1},
    {"6018", "60", 90, 140, 24, 1.5},
    {"6019", "60", 95, 145, 24, 1.5},
    {"6020", "60", 100, 150, 24, 1.5},
    // Dimension series 02
    {"623", "62", 3, 10, 4, 0.15},
    {"624", "62", 4, 13, 5, 0.2},
    {"625", "62", 5, 16, 5, 0.3},
    {"626", "62", 6, 19, 6, 0.3},
    {"627", "62", 7, 22, 7, 0.3},
    {"628", "62", 8, 24, 8, 0.3},
    {"629", "62", 9, 26, 8, 0.3},
    {"6200", "62", 10, 30, 9, 0.6},
    {"6201", "62", 12, 32, 10, 0.6},
    {"6202", "62", 15, 35, 11, 0.6},
    {"6203", "62", 17, 40, 12, 0.6},
    {"6204", "62", 20, 47, 14, 1.0},
    {"6205", "62", 25, 52, 15, 1.0},
    {"6206", "62", 30, 62, 16, 1.0},
    {"6207", "62", 35, 72, 17, 1.1},
    {"6208", "62", 40, 80, 18, 1.1},
    {"6209", "62", 45, 85, 19, 1.1},
    {"6210", "62", 50, 90, 20, 1.1},
    {"6211", "62", 55, 100, 21, 1.5},
    {"6212", "62", 60, 110, 22, 1.5},
    {"6213", "62", 65, 120, 23, 1.5},
    {"6214", "62", 70, 125, 24, 1.5},
    {"6215", "62", 75, 130, 25, 1.5},
    {"6216", "62", 80, 140, 26, 2},
    {"6217", "62", 85, 150, 28, 2},
    {"6218", "62", 90, 160, 30, 2},
    {"6219", "62", 95, 170, 32, 2.1},
    {"6220", "62", 100, 180, 34, 2.1},
    // Dimension series 03
    {"634", "63", 4, 16, 5, 0.3},
    {"635", "63", 5, 19, 6, 0.3},
    {"6300", "63", 10, 35, 11, 0.6},
    {"6301", "63", 12, 37, 12, 1.0},
    {"6302", "63", 15, 42, 13, 1.0},
    {"6303", "63", 17, 47, 14, 1.0},
    {"6304", "63", 20, 52, 15, 1.1},
    {"6305", "63", 25, 62, 17, 1.1},
    {"6306", "63", 30, 72, 19, 1.1},
    {"6307", "63", 35, 80, 21, 1.5},
    {"6308", "63", 40, 90, 23, 1.5},
    {"6309", "63", 45, 100, 25, 1.5},
    {"6310", "63", 50, 110, 27, 2},
    {"6311", "63", 55, 120, 29, 2},
    {"6312", "63", 60, 130, 31, 2.1},
    {"6313", "63", 65, 140, 33, 2.1},
    {"6314", "63", 70, 150, 35, 2.1},
    {"6315", "63", 75, 160, 37, 2.1},
    {"6316", "63", 80, 170, 39, 2.1},
    {"6317", "63", 85, 180, 41, 3},
    {"6318", "63", 90, 190, 43, 3},
    {"6319", "63", 95, 200, 45, 3},
    {"6320", "63", 100, 215, 47, 3},
};

// ISO 492:2014, radial bearings, normal tolerance class: t_Δdmp for the
// inner ring and t_ΔDmp for the outer, in micrometres, by nominal size
// "over .. up to and including". Only the steps the rows above reach.
struct Step {
  double over, upTo, lowerUm;
};
// The steps from 50 mm bore and 80 mm outside were checked against SKF's
// reprint of them (PUB BU/P1 17000/1 EN, section A.2 table 2, p. 38).
constexpr Step kBoreSteps[] = {{0.6, 2.5, -8}, {2.5, 10, -8}, {10, 18, -8},
                               {18, 30, -10},  {30, 50, -12}, {50, 80, -15},
                               {80, 120, -20}};
constexpr Step kOutsideSteps[] = {
    {2.5, 6, -8},    {6, 18, -8},     {18, 30, -9},
    {30, 50, -11},   {50, 80, -13},   {80, 120, -15},
    {120, 150, -18}, {150, 180, -25}, {180, 250, -30}};

std::string Upper(std::string s) {
  for (char& c : s)
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return s;
}

// Single-row angular-contact ball bearings, series 718, 70 and 72: ISO 15
// is one plan for every radial bearing, and an angular-contact bearing of a
// bore code has the d, D and B of the deep-groove row of diameter series 8, 0
// or 2 (checked from bore 35 to 100 against SKF's "Rolling bearings" table
// 3.1, pp. 410-421, for 72..BE, and its "Super-precision bearings", PUB
// BU/P1 13383/2 EN (2016), table 2.1, pp. 214-245, for 70 and 718). r_s min
// is the larger, back-face chamfer r1,2, which is the deep-groove row's
// (7208 BE 1.1, 71816 CD 0.6). The contact angle is written in the
// designation as SKF and ISO write it: C 15°, AC 25°, B 40°
// (Rolling bearings p. 404; Super-precision p. 129). Bores 10 to 100.
struct Angle {
  const char* code;
  double deg;
};
constexpr Angle kAngles[] = {{"C", 15.0}, {"AC", 25.0}, {"B", 40.0}};

const std::vector<BearingRow>& Rows() {
  static const std::vector<BearingRow> rows = [] {
    // Designations outlive the vector: a deque never moves what it holds.
    static std::deque<std::string> names;
    std::vector<BearingRow> out = kRows;
    const std::pair<const char*, const char*> from[] = {
        {"618", "718"}, {"60", "70"}, {"62", "72"}};
    for (const auto& [deep, angular] : from)
      for (const BearingRow& r : kRows) {
        if (std::string(r.series) != deep || r.d < 10.0)
          continue;
        for (const Angle& a : kAngles) {
          names.push_back("7" + std::string(r.designation).substr(1) + " " +
                          a.code);
          BearingRow row = r;
          row.designation = names.back().c_str();
          row.series = angular;
          row.contactDeg = a.deg;
          out.push_back(row);
        }
      }
    return out;
  }();
  return rows;
}

std::vector<const BearingRow*> Matching(double diameter, bool bore) {
  std::vector<const BearingRow*> out;
  for (const BearingRow& r : Rows())
    if (std::abs((bore ? r.d : r.D) - diameter) < 1e-3)
      out.push_back(&r);
  return out;
}

} // namespace

const std::vector<BearingRow>& AllBearings() { return Rows(); }

std::string KnownBearingSeries() {
  return "618, 619, 60, 62, 63 (deep-groove); 718, 70, 72 (angular-contact)";
}

std::string KnownBearings() {
  std::string out;
  std::string series;
  for (const BearingRow& r : Rows()) {
    // An angular-contact size is listed once, its angles after it.
    if (r.AngularContact() && r.contactDeg != kAngles[0].deg)
      continue;
    if (series != r.series) {
      if (!out.empty())
        out += "; ";
      series = r.series;
      out += series + ": ";
    } else {
      out += ", ";
    }
    if (r.AngularContact()) {
      const std::string des = r.designation;
      out += des.substr(0, des.find(' ')) + " C/AC/B";
    } else {
      out += r.designation;
    }
  }
  return out;
}

const BearingRow* FindBearing(const std::string& designation,
                              std::string* why) {
  for (const BearingRow& r : Rows())
    if (designation == r.designation)
      return &r;
  if (why == nullptr)
    return nullptr;
  const std::string upper = Upper(designation);
  // An angular-contact size: its angle missing, written another way, or
  // followed by a supplier's suffix (E design, P precision class, GB
  // preload, D high-capacity) — each said as what it is.
  for (const BearingRow& r : Rows()) {
    if (!r.AngularContact() || r.contactDeg != kAngles[0].deg)
      continue;
    const std::string des = r.designation;
    const std::string base = des.substr(0, des.find(' '));
    if (upper.compare(0, base.size(), base) != 0)
      continue;
    std::string rest = upper.substr(base.size());
    if (!rest.empty() && std::isdigit(static_cast<unsigned char>(rest[0])))
      continue; // a longer number, not this size
    while (!rest.empty() && rest[0] == ' ')
      rest.erase(0, 1);
    const std::string choices = "\"" + base + " C\" (15°), \"" + base +
                                " AC\" (25°) or \"" + base + " B\" (40°)";
    if (rest.empty()) {
      *why = "\"" + designation +
             "\" is an angular-contact bearing with no contact angle — the "
             "angle decides how much axial load it takes and how a pair is "
             "arranged, so it is part of what is ordered: ask for " +
             choices;
      return nullptr;
    }
    const char* angle = rest.compare(0, 2, "AC") == 0 ? "AC"
                        : rest[0] == 'B'              ? "B"
                        : rest[0] == 'C'              ? "C"
                                                      : nullptr;
    const std::string bare =
        angle != nullptr ? base + " " + angle : std::string{};
    *why = "\"" + designation + "\" is " +
           (angle != nullptr
                ? bare +
                      " with a supplier's suffix (a design, precision or "
                      "preload code), which this build does not model. "
                      "Ask for \"" +
                      bare + "\" and note the variant on the order."
                : "an angular-contact size with an angle this build does not "
                  "carry — ask for " +
                      choices);
    return nullptr;
  }
  // A shield or seal suffix on a designation the table has: say which.
  for (const BearingRow& r : kRows) {
    const std::string bare = r.designation;
    // Only a suffix that starts a new word: "62001" is not 6200 with a
    // suffix, it is a designation nobody makes.
    if (upper.size() > bare.size() &&
        upper.compare(0, bare.size(), bare) == 0 &&
        (upper[bare.size()] == '-' || upper[bare.size()] == ' ' ||
         std::isalpha(static_cast<unsigned char>(upper[bare.size()])))) {
      *why = "\"" + designation + "\" is " + bare +
             " with a suffix — a shield or seal (2Z, ZZ, 2RS) does not change "
             "an ISO 15 dimension, and this build does not model one, so the "
             "BOM would call a sealed bearing open. Ask for \"" +
             bare + "\" and note the variant on the order.";
      return nullptr;
    }
  }
  *why = "\"" + designation +
         "\" is not a ball bearing this build carries (ISO 15, series " +
         KnownBearingSeries() + ", bores 3 to 100 mm) — it carries " +
         KnownBearings();
  return nullptr;
}

std::vector<const BearingRow*> BearingsForBore(double diameter) {
  return Matching(diameter, true);
}

std::vector<const BearingRow*> BearingsForOutside(double diameter) {
  return Matching(diameter, false);
}

std::vector<const BearingRow*> BearingsFrom(const std::string& series,
                                            double minBore, std::string* why) {
  std::vector<const BearingRow*> out;
  bool knownSeries = series.empty();
  double largest = 0.0;
  for (const BearingRow& r : Rows()) {
    if (!series.empty() && series != r.series)
      continue;
    knownSeries = true;
    largest = std::max(largest, r.d);
    if (r.d >= minBore - 1e-9)
      out.push_back(&r);
  }
  if (!knownSeries) {
    if (why != nullptr)
      *why = "no bearing series \"" + series + "\" — this build carries " +
             KnownBearingSeries();
    return {};
  }
  std::stable_sort(
      out.begin(), out.end(),
      [](const BearingRow* a, const BearingRow* b) { return a->d < b->d; });
  if (out.empty() && why != nullptr) {
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "no bearing%s%s takes a %.3g mm bore: the largest bore "
                  "carried is %.3g mm",
                  series.empty() ? "" : " of series ", series.c_str(), minBore,
                  largest);
    *why = buf;
  }
  return out;
}

namespace {
std::optional<BearingBand> Band(const Step* begin, const Step* end,
                                double size) {
  for (const Step* s = begin; s != end; ++s)
    if (size > s->over && size <= s->upTo)
      return BearingBand{s->lowerUm / 1000.0, 0.0};
  return std::nullopt;
}
} // namespace

std::optional<BearingBand> BoreTolerance(double d) {
  return Band(std::begin(kBoreSteps), std::end(kBoreSteps), d);
}

std::optional<BearingBand> OutsideTolerance(double D) {
  return Band(std::begin(kOutsideSteps), std::end(kOutsideSteps), D);
}

namespace {

constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
constexpr const char* kWeb =
    "SKF product pages, skf.com (technical specification, read 2026-11-29)";

// SKF, "Rolling bearings", PUB BU/P1 17000 EN (2018), product table 1.1
// "Single row deep groove ball bearings", pp. 260-273: the columns
// "Abutment and fillet dimensions" — d_a min, d_a max, D_a max, r_a max, mm.
// bd_warehouse's SKF-derived open-bearing table (d_a, D_a, r_a; bores to
// 10 mm) agrees with every row it has, 619/8's open-row d_a min of 10 among
// them.
//
// SKF prints d_a max only for a CAPPED bearing: a shoulder above it reaches
// the shield or seal. The open row's column is a dash. The body is drawn
// shielded, so each row below is read ENTIRE from the 2Z row where SKF lists
// one, else from the capped row it lists (2RS1 for the 618/619 sizes from
// 20 mm), else from the open row with no d_a max. Only 619/8 differs between
// its open and 2Z rows (d_a min 10 against 9.5).
//
// Not here because SKF lists no such bearing: 618/3, 619/3, 605, 606. Those
// stay unverified rather than borrowing a neighbour's numbers.
//
// From bore 35 the rows are read from SKF's product pages (skf.com, the
// "Technical specification" of each, read 2026-11-29), which refine several
// printed values (6008-2Z's D_a max 63 in print, 63.4 online; 6009-2Z's
// 51/54/69 against 50.8/54.7/69.2); the three whose page did not load
// (61914, 61915, 61919, each 2RS1) and the open 61920 are the 2018 print's,
// pp. 285-291, and say so by carrying no `source`. The 618 sizes from 35 have
// no 2Z, so they read the 2RS1 row; 61917, 61918 and 61920 have no capped
// row, so no d_a max.
const BearingAbutment kAbutments[] = {
    // designation, d_a min, d_a max, variant, D_a max, r_a max
    {"618/4", 4.6, kNone, nullptr, 8.4, 0.1},
    {"618/5", 5.8, kNone, nullptr, 10.2, 0.1},
    {"618/6", 6.8, kNone, nullptr, 12.2, 0.1},
    {"618/7", 7.8, kNone, nullptr, 13.2, 0.1},
    {"618/8", 9.4, kNone, nullptr, 14.6, 0.2},
    {"618/9", 10.4, kNone, nullptr, 15.6, 0.2},
    {"61800", 12, 12.5, "2Z", 17, 0.3},
    {"61801", 14, 14.7, "2Z", 19, 0.3},
    {"61802", 17, 17.8, "2Z", 22, 0.3},
    {"61803", 19, 19.6, "2Z", 24, 0.3},
    {"61804", 22, 23.6, "2RS1", 30, 0.3},
    {"61805", 27, 27.3, "2RS1", 35, 0.3},
    {"61806", 32, 32.5, "2RS1", 40, 0.3},
    {"61807", 37, 38, "2RS1", 45, 0.3, kWeb},
    {"61808", 42, 42, "2RS1", 50, 0.3, kWeb},
    {"61809", 47, 49, "2RS1", 56, 0.3, kWeb},
    {"61810", 52, 55, "2RS1", 63, 0.3, kWeb},
    {"61811", 57, 60.5, "2RS1", 70, 0.3, kWeb},
    {"61812", 62, 65.5, "2RS1", 76, 0.3, kWeb},
    {"61813", 68.2, 71.5, "2RS1", 81.8, 0.6, kWeb},
    {"61814", 73.2, 76.5, "2RS1", 86.8, 0.6, kWeb},
    {"61815", 78.2, 81.5, "2RS1", 91.8, 0.6, kWeb},
    {"61816", 83.2, 86.5, "2RS1", 96.8, 0.6, kWeb},
    {"61817", 89.6, 93.1, "2RS1", 105, 1, kWeb},
    {"61818", 94.6, 98.1, "2RS1", 110, 1, kWeb},
    {"61819", 99.6, 102.9, "2RS1", 115, 1, kWeb},
    {"61820", 105, 107.9, "2RS1", 120, 1, kWeb},
    {"619/4", 4.8, 5.8, "2Z", 10.2, 0.1},
    {"619/5", 6.4, 7.5, "2Z", 11.6, 0.2},
    {"619/6", 7.4, 8, "2Z", 13.6, 0.2},
    {"619/7", 9, 9.7, "2Z", 15, 0.3},
    {"619/8", 9.5, 9.8, "2Z", 17, 0.3},
    {"619/9", 11, 11.5, "2Z", 18, 0.3},
    {"61900", 12, 12.9, "2Z", 20, 0.3},
    {"61901", 14, 15.8, "2Z", 22, 0.3},
    {"61902", 17, 18.3, "2Z", 26, 0.3},
    {"61903", 19, 20.3, "2Z", 28, 0.3},
    {"61904", 22, 23, "2RS1", 35, 0.3},
    {"61905", 27, 29, "2RS1", 40, 0.3},
    {"61906", 32, 34, "2RS1", 45, 0.3},
    {"61907", 38.2, 41.5, "2RS1", 51.8, 0.6, kWeb},
    {"61908", 43.2, 46.8, "2RS1", 58.8, 0.6, kWeb},
    {"61909", 48.2, 52.3, "2RS1", 64.8, 0.6, kWeb},
    {"61910", 53.2, 56.8, "2RS1", 68.8, 0.6, kWeb},
    {"61911", 59.6, 63.1, "2RS1", 75.4, 1, kWeb},
    {"61912", 64.6, 68.2, "2RS1", 80.4, 1, kWeb},
    {"61913", 69.6, 73, "2RS1", 85.4, 1, kWeb},
    {"61914", 75, 79, "2RS1", 95, 1, nullptr},
    {"61915", 80, 84, "2RS1", 100, 1, nullptr},
    {"61916", 84.6, 89.7, "2RS1", 105, 1, kWeb},
    {"61917", 91, kNone, nullptr, 114, 1, kWeb},
    {"61918", 96, kNone, nullptr, 119, 1, kWeb},
    {"61919", 101, 105, "2RS1", 124, 1, nullptr},
    {"61920", 106, kNone, nullptr, 134, 1, nullptr},
    {"604", 5.4, 6, "2Z", 10.6, 0.2},
    {"607", 9, 11, "2Z", 17, 0.3},
    {"608", 10, 12, "2Z", 20, 0.3},
    {"609", 11, 14.3, "2Z", 22, 0.3},
    {"6000", 12, 14.7, "2Z", 24, 0.3},
    {"6001", 14, 16.9, "2Z", 26, 0.3},
    {"6002", 17, 20.4, "2Z", 30, 0.3},
    {"6003", 19, 22.9, "2Z", 33, 0.3},
    {"6004", 23.2, 27.1, "2Z", 38.8, 0.6},
    {"6005", 28.2, 31.9, "2Z", 43.8, 0.6},
    {"6006", 34.6, 38.1, "2Z", 50, 1},
    {"6007", 39.6, 43.7, "2Z", 57.4, 1, kWeb},
    {"6008", 44.6, 49.2, "2Z", 63.4, 1, kWeb},
    {"6009", 50.8, 54.7, "2Z", 69.2, 1, kWeb},
    {"6010", 54.6, 59.7, "2Z", 75.4, 1, kWeb},
    {"6011", 61, 66.2, "2Z", 84, 1, kWeb},
    {"6012", 66, 71.2, "2Z", 89, 1, kWeb},
    {"6013", 71, 76.2, "2Z", 94, 1, kWeb},
    {"6014", 76, 82.8, "2Z", 104, 1, kWeb},
    {"6015", 81, 87.8, "2Z", 109, 1, kWeb},
    {"6016", 86, 94.3, "2Z", 119, 1, kWeb},
    {"6017", 92, 99.3, "2Z", 123, 1, kWeb},
    {"6018", 97, 105.9, "2Z", 133, 1.5, kWeb},
    {"6019", 102, 111, "2Z", 138, 1.5, kWeb},
    {"6020", 107, 115.9, "2Z", 143, 1.5, kWeb},
    {"623", 4.2, 5.1, "2Z", 8.8, 0.1},
    {"624", 5.8, 6.6, "2Z", 11.2, 0.2},
    {"625", 7.4, 8.3, "2Z", 13.6, 0.3},
    {"626", 8.4, 11, "2Z", 16.6, 0.3},
    {"627", 9.4, 12.1, "2Z", 19.6, 0.3},
    {"628", 10.4, 14.4, "2Z", 21.6, 0.3},
    {"629", 11.4, 14.7, "2Z", 23.6, 0.3},
    {"6200", 14.2, 16.9, "2Z", 25.8, 0.6},
    {"6201", 16.2, 18.4, "2Z", 27.8, 0.6},
    {"6202", 19.2, 21.6, "2Z", 30.8, 0.6},
    {"6203", 21.2, 24.4, "2Z", 35.8, 0.6},
    {"6204", 25.6, 28.7, "2Z", 41.4, 1},
    {"6205", 30.6, 34.3, "2Z", 46.4, 1},
    {"6206", 35.6, 40.3, "2Z", 56, 1},
    {"6207", 42, 46.8, "2Z", 65, 1, kWeb},
    {"6208", 47, 52.5, "2Z", 73, 1, kWeb},
    {"6209", 52, 57.5, "2Z", 78, 1, kWeb},
    {"6210", 57, 62.4, "2Z", 83, 1, kWeb},
    {"6211", 64, 69, "2Z", 91, 1.5, kWeb},
    {"6212", 69, 75.4, "2Z", 101, 1.5, kWeb},
    {"6213", 74, 83.2, "2Z", 111, 1.5, kWeb},
    {"6214", 79, 87, "2Z", 116, 1.5, kWeb},
    {"6215", 84, 92, "2Z", 121, 1.5, kWeb},
    {"6216", 91, 100.9, "2Z", 129, 2, kWeb},
    {"6217", 96, 105.9, "2Z", 139, 2, kWeb},
    {"6218", 101, 112, "2Z", 149, 2, kWeb},
    {"6219", 107, 118, "2Z", 158, 2, kWeb},
    {"6220", 112, 124, "2Z", 168, 2, kWeb},
    {"634", 6.4, 8.3, "2Z", 13.6, 0.3},
    {"635", 7.4, 10.6, "2Z", 16.6, 0.3},
    {"6300", 14.2, 17.4, "2Z", 30.8, 0.6},
    {"6301", 17.6, 19.4, "2Z", 31.4, 1},
    {"6302", 20.6, 23.6, "2Z", 36.4, 1},
    {"6303", 22.6, 26.4, "2Z", 41.4, 1},
    {"6304", 27, 30.3, "2Z", 45, 1},
    {"6305", 32, 36.5, "2Z", 55, 1},
    {"6306", 37, 44.5, "2Z", 65, 1},
    {"6307", 44, 49.5, "2Z", 71, 1.5, kWeb},
    {"6308", 49, 56, "2Z", 81, 1.5, kWeb},
    {"6309", 54, 62.1, "2Z", 91, 1.5, kWeb},
    {"6310", 61, 68.7, "2Z", 99, 2, kWeb},
    {"6311", 66, 75.2, "2Z", 109, 2, kWeb},
    {"6312", 72, 81.8, "2Z", 118, 2, kWeb},
    {"6313", 77, 88.3, "2Z", 128, 2, kWeb},
    {"6314", 82, 94.9, "2Z", 138, 2, kWeb},
    {"6315", 87, 100.9, "2Z", 148, 2, kWeb},
    {"6316", 92, 107.9, "2Z", 158, 2, kWeb},
    {"6317", 99, 114.9, "2Z", 166, 2.5, kWeb},
    {"6318", 104, 120.9, "2Z", 176, 2.5, kWeb},
    {"6319", 109, 127, "2Z", 186, 2.5, kWeb},
    {"6320", 114, 135.9, "2Z", 201, 2.5, kWeb},
};

} // namespace

const BearingAbutment* AbutmentOf(const std::string& designation) {
  for (const BearingAbutment& a : kAbutments)
    if (designation == a.designation)
      return &a;
  return nullptr;
}

const char* AbutmentSourceOf(const BearingAbutment& row) {
  return row.source != nullptr ? row.source : AbutmentSource();
}

const char* AbutmentSource() {
  return "SKF Rolling bearings, PUB BU/P1 17000 EN (2018), table 1.1";
}

} // namespace parts
