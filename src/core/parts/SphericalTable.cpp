// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/parts/SphericalTable.h"

#include <cctype>
#include <cmath>
#include <cstdio>

namespace parts {

namespace {

// SKF, "Spherical plain bearings and rod ends", PUB BU/P1 06116/1 EN (May
// 2013), product table 2.1 "Radial spherical plain bearings, steel/steel,
// metric sizes", pp. 104-107: d, D, B, C, dk, α, r1 min (inner ring), r2 min
// (outer ring), mass. SKF states (p. 100) that GE dimensions follow
// ISO 12240-1:1998; every row agrees with its Table 1 (dimension series E)
// but dk at d 25 and 30, where ISO prints 35 and 40 as reference values and
// SKF its own 35.5 and 40.7 (taken here: it is the ball that is bought).
const std::vector<SphericalBearingRow> kBearings = {
    // designation, d, D, B, C, dk, alpha, r1s, r2s, mass
    {"GE 6 E", 6, 14, 6, 4, 10, 13, 0.3, 0.3, 0.004},
    {"GE 8 E", 8, 16, 8, 5, 13, 15, 0.3, 0.3, 0.008},
    {"GE 10 E", 10, 19, 9, 6, 16, 12, 0.3, 0.3, 0.012},
    {"GE 12 E", 12, 22, 10, 7, 18, 10, 0.3, 0.3, 0.017},
    {"GE 15 ES", 15, 26, 12, 9, 22, 8, 0.3, 0.3, 0.032},
    {"GE 17 ES", 17, 30, 14, 10, 25, 10, 0.3, 0.3, 0.050},
    {"GE 20 ES", 20, 35, 16, 12, 29, 9, 0.3, 0.3, 0.065},
    {"GE 25 ES", 25, 42, 20, 16, 35.5, 7, 0.6, 0.6, 0.12},
    {"GE 30 ES", 30, 47, 22, 18, 40.7, 6, 0.6, 0.6, 0.16},
    {"GE 35 ES", 35, 55, 25, 20, 47, 6, 0.6, 1, 0.23},
    {"GE 40 ES", 40, 62, 28, 22, 53, 7, 0.6, 1, 0.32},
    {"GE 45 ES", 45, 68, 32, 25, 60, 7, 0.6, 1, 0.46},
    {"GE 50 ES", 50, 75, 35, 28, 66, 6, 0.6, 1, 0.56},
    {"GE 60 ES", 60, 90, 44, 36, 80, 6, 1, 1, 1.10},
    {"GE 70 ES", 70, 105, 49, 40, 92, 6, 1, 1, 1.55},
    {"GE 80 ES", 80, 120, 55, 45, 105, 6, 1, 1, 2.30},
};

// One size of one rod-end family, before the hand is written into its
// designation.
struct Size {
  int d;
  const char* thread;
  double B, dk, C1, d2, h, threadLen, neck, shank, alpha, mass;
};

// Same catalogue. Series K (ISO 12240-4:1998 dimension series K, the
// catalogue's table 1 on p. 168), steel/bronze:
//  * table 6.6 "Rod ends with a female thread", pp. 184-185, SIKAC..M:
//    d, G, B, dk, C1 max, d2 max, h1, l3 min, d3 (neck), d4 max (shank), α;
//  * table 6.7 "Rod ends with a male thread", pp. 186-187, SAKAC..M:
//    d, G, B, dk, C1 max, d2 max, h, l1 min, α.
// Series E (dimension series E), steel/steel:
//  * table 6.1, pp. 172-173, SI..E(S): as SIKAC; d4 max from ISO 12240-4
//    Table 1, which SKF does not print;
//  * table 6.3, pp. 178-179, SA..E(S): as SAKAC.
// A coarse thread is printed without its pitch ("M 10"): it is ISO 262's
// coarse pitch, which is what "M10" resolves to. The left-hand designation
// is the catalogue's "left-hand thread" column: the same thread, prefix L
// (p. 190).
const Size kSikac[] = {
    {5, "M5", 8, 11.1, 7.5, 19, 27, 8, 9, 12, 13, 0.017},
    {6, "M6", 9, 12.7, 7.5, 21, 30, 9, 10, 14, 13, 0.025},
    {8, "M8", 12, 15.8, 9.5, 25, 36, 12, 12.5, 17, 14, 0.043},
    {10, "M10", 14, 19, 11.5, 29, 43, 15, 15, 20, 13, 0.072},
    {12, "M12", 16, 22.2, 12.5, 33, 50, 18, 17.5, 23, 13, 0.11},
    {14, "M14", 19, 25.4, 14.5, 37, 57, 21, 20, 27, 16, 0.16},
    {16, "M16", 21, 28.5, 15.5, 43, 64, 24, 22, 29, 15, 0.22},
    {18, "M18x1.5", 23, 31.7, 17.5, 47, 71, 27, 25, 32, 15, 0.30},
    {20, "M20x1.5", 25, 34.9, 18.5, 51, 77, 30, 27.5, 37, 14, 0.40},
    {22, "M22x1.5", 28, 38.1, 21, 55, 84, 33, 30, 40, 15, 0.50},
    {25, "M24x2", 31, 42.8, 23, 61, 94, 36, 33.5, 44, 15, 0.65},
    {30, "M30x2", 37, 50.8, 27, 71, 110, 45, 40, 52, 17, 1.15},
};
const Size kSakac[] = {
    {5, "M5", 8, 11.1, 6, 19, 33, 19, 0, 0, 13, 0.013},
    {6, "M6", 9, 12.7, 6.75, 21, 36, 21, 0, 0, 13, 0.020},
    {8, "M8", 12, 15.8, 9, 25, 42, 25, 0, 0, 14, 0.032},
    {10, "M10", 14, 19, 10.5, 29, 48, 28, 0, 0, 13, 0.054},
    {12, "M12", 16, 22.2, 12, 33, 54, 32, 0, 0, 13, 0.085},
    {14, "M14", 19, 25.4, 13.5, 37, 60, 36, 0, 0, 16, 0.13},
    {16, "M16", 21, 28.5, 15, 43, 66, 37, 0, 0, 16, 0.19},
    {18, "M18x1.5", 23, 31.7, 16.5, 47, 72, 41, 0, 0, 16, 0.26},
    {20, "M20x1.5", 25, 34.9, 18, 51, 78, 45, 0, 0, 16, 0.34},
    {22, "M22x1.5", 28, 38.1, 20, 55, 84, 48, 0, 0, 16, 0.44},
    {25, "M24x2", 31, 42.8, 22, 61, 94, 55, 0, 0, 15, 0.60},
    {30, "M30x2", 37, 50.8, 25, 71, 110, 66, 0, 0, 17, 1.05},
};
const Size kSi[] = {
    {6, "M6", 6, 10, 4.5, 22, 30, 11, 11, 14, 13, 0.023},
    {8, "M8", 8, 13, 6.5, 25, 36, 15, 13, 17, 15, 0.036},
    {10, "M10", 9, 16, 7.5, 30, 43, 15, 16, 20, 12, 0.065},
    {12, "M12", 10, 18, 8.5, 35, 50, 18, 19, 23, 10, 0.11},
    {15, "M14", 12, 22, 10.5, 41, 61, 21, 22, 27, 8, 0.18},
    {17, "M16", 14, 25, 11.5, 47, 67, 24, 25, 31, 10, 0.25},
    {20, "M20x1.5", 16, 29, 13.5, 54, 77, 30, 28, 36, 9, 0.36},
    {25, "M24x2", 20, 35.5, 18, 65, 94, 36, 35, 44, 7, 0.65},
    {30, "M30x2", 22, 40.7, 20, 75, 110, 45, 42, 52, 6, 1.00},
};
const Size kSa[] = {
    {6, "M6", 6, 10, 4.5, 22, 36, 16, 0, 0, 13, 0.017},
    {8, "M8", 8, 13, 6.5, 25, 42, 21, 0, 0, 15, 0.029},
    {10, "M10", 9, 16, 7.5, 30, 48, 26, 0, 0, 12, 0.053},
    {12, "M12", 10, 18, 8.5, 35, 54, 28, 0, 0, 10, 0.078},
    {15, "M14", 12, 22, 10.5, 41, 63, 34, 0, 0, 8, 0.13},
    {17, "M16", 14, 25, 11.5, 47, 69, 36, 0, 0, 10, 0.19},
    {20, "M20x1.5", 16, 29, 13.5, 54, 78, 43, 0, 0, 9, 0.32},
    {25, "M24x2", 20, 35.5, 18, 65, 94, 53, 0, 0, 7, 0.53},
    {30, "M30x2", 22, 40.7, 20, 75, 110, 65, 0, 0, 6, 0.90},
};

template <size_t N>
void AddFamily(std::vector<RodEndRow>& out, const Size (&sizes)[N],
               const char* series, bool male, const char* rh, const char* lh,
               bool eSuffix) {
  for (bool right : {true, false})
    for (const Size& s : sizes) {
      RodEndRow r;
      const std::string suffix =
          eSuffix ? (s.d <= 12 ? " E" : " ES") : std::string(" M");
      r.designation =
          std::string(right ? rh : lh) + " " + std::to_string(s.d) + suffix;
      r.series = series;
      r.male = male;
      r.rightHand = right;
      r.d = s.d;
      r.B = s.B;
      r.dk = s.dk;
      r.C1 = s.C1;
      r.d2 = s.d2;
      r.h = s.h;
      r.threadLen = s.threadLen;
      r.neck = s.neck;
      r.shank = s.shank;
      r.thread = s.thread;
      r.alphaDeg = s.alpha;
      r.massKg = s.mass;
      out.push_back(std::move(r));
    }
}

const std::vector<RodEndRow>& RodEnds() {
  static const std::vector<RodEndRow> rows = [] {
    std::vector<RodEndRow> out;
    AddFamily(out, kSikac, "K", false, "SIKAC", "SILKAC", false);
    AddFamily(out, kSakac, "K", true, "SAKAC", "SALKAC", false);
    AddFamily(out, kSi, "E", false, "SI", "SIL", true);
    AddFamily(out, kSa, "E", true, "SA", "SAL", true);
    return out;
  }();
  return rows;
}

std::string Squash(const std::string& s) {
  std::string out;
  for (char c : s)
    if (c != ' ')
      out += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return out;
}

} // namespace

const std::vector<SphericalBearingRow>& AllSphericalBearings() {
  return kBearings;
}
const std::vector<RodEndRow>& AllRodEnds() { return RodEnds(); }

const char* SphericalSource() {
  return "SKF Spherical plain bearings and rod ends, PUB BU/P1 06116/1 EN "
         "(2013)";
}

std::string KnownSphericalBearings() {
  std::string out;
  for (const SphericalBearingRow& r : kBearings)
    out += (out.empty() ? "" : ", ") + std::string(r.designation);
  return out;
}

std::string KnownRodEnds() {
  // One list per family, by size: 96 designations read as four lines.
  std::string out;
  std::string family;
  for (const RodEndRow& r : RodEnds()) {
    const std::string f = r.designation.substr(0, r.designation.find(' '));
    if (f != family) {
      family = f;
      out += (out.empty() ? "" : "; ") + f + ": ";
    } else {
      out += ", ";
    }
    out += r.designation.substr(r.designation.find(' ') + 1);
  }
  return out;
}

const SphericalBearingRow* FindSphericalBearing(const std::string& designation,
                                                std::string* why) {
  for (const SphericalBearingRow& r : kBearings)
    if (designation == r.designation)
      return &r;
  if (why == nullptr)
    return nullptr;
  const std::string want = Squash(designation);
  for (const SphericalBearingRow& r : kBearings) {
    const std::string bare = Squash(r.designation);
    if (want == bare) {
      *why = "\"" + designation + "\" is written \"" + r.designation +
             "\" — ask for it as the catalogue writes it";
      return nullptr;
    }
    if (want.size() > bare.size() && want.compare(0, bare.size(), bare) == 0 &&
        !std::isdigit(static_cast<unsigned char>(want[bare.size()]))) {
      *why = "\"" + designation + "\" is " + r.designation +
             " with a suffix — a seal (2RS) is another product, which this "
             "build does not model. Ask for \"" +
             r.designation + "\" and note the variant on the order.";
      return nullptr;
    }
  }
  *why = "\"" + designation +
         "\" is not a spherical plain bearing this build carries "
         "(ISO 12240-1 dimension series E, steel/steel: " +
         KnownSphericalBearings() + ")";
  return nullptr;
}

const RodEndRow* FindRodEnd(const std::string& designation, std::string* why) {
  for (const RodEndRow& r : RodEnds())
    if (designation == r.designation)
      return &r;
  if (why == nullptr)
    return nullptr;
  const std::string want = Squash(designation);
  for (const RodEndRow& r : RodEnds()) {
    const std::string bare = Squash(r.designation);
    if (want == bare) {
      *why = "\"" + designation + "\" is written \"" + r.designation +
             "\" — ask for it as the catalogue writes it";
      return nullptr;
    }
    if (want.size() > bare.size() && want.compare(0, bare.size(), bare) == 0 &&
        !std::isdigit(static_cast<unsigned char>(want[bare.size()]))) {
      *why = "\"" + designation + "\" is " + r.designation +
             " with a suffix (/VZ019, 2RS) — another product, which this "
             "build does not model. Ask for \"" +
             r.designation + "\" and note the variant on the order.";
      return nullptr;
    }
  }
  *why = "\"" + designation +
         "\" is not a rod end this build carries (ISO 12240-4 series K and "
         "E; an L in the prefix is the left-hand thread) — " +
         KnownRodEnds();
  return nullptr;
}

bool InnerRingOf(const std::string& designation, InnerRingDims& out,
                 std::string* why) {
  if (const SphericalBearingRow* g = FindSphericalBearing(designation)) {
    out = {g->d, g->B, g->dk, g->r1Min};
    return true;
  }
  if (const RodEndRow* r = FindRodEnd(designation)) {
    // r1 min, the catalogue's: 0.6 on SI/SA 25 and 30 ES, 0.3 elsewhere.
    const bool wide = r->series[0] == 'E' && r->d >= 25.0;
    out = {r->d, r->B, r->dk, wide ? 0.6 : 0.3};
    return true;
  }
  if (why != nullptr)
    *why = "\"" + designation +
           "\" is neither a spherical plain bearing nor a rod end this "
           "build carries — " +
           KnownSphericalBearings() + "; " + KnownRodEnds();
  return false;
}

} // namespace parts
