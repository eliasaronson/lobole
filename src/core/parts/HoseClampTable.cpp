// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/parts/HoseClampTable.h"

#include "core/parts/FastenerTable.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>

namespace parts {

namespace {

constexpr const char* kStem = "din3017_1";

std::string Mm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%g", v);
  return buf;
}

std::string AllSizes(const std::vector<HoseClampRow>& rows) {
  std::string out;
  for (const HoseClampRow& r : rows)
    out += (out.empty() ? "" : ", ") + r.size;
  return out;
}

} // namespace

const std::vector<HoseClampRow>* HoseClamps(std::string* why) {
  static std::mutex mu;
  static std::optional<std::vector<HoseClampRow>> rows;
  std::lock_guard<std::mutex> lock(mu);
  if (rows)
    return &*rows;
  std::string err;
  const TableFile* file = Load(kStem, &err);
  if (file == nullptr || file->tables.empty()) {
    if (why)
      *why = "the DIN 3017-1 hose clamp table did not load: " + err;
    return nullptr;
  }
  const Table& t = file->tables.front();
  std::vector<HoseClampRow> out;
  for (const std::string& key : t.order) {
    const auto& row = t.rows.at(key);
    const auto num = [&](const char* col) -> std::optional<double> {
      const auto it = row.find(col);
      if (it == row.end())
        return std::nullopt;
      return it->second;
    };
    HoseClampRow r;
    r.size = key;
    const auto need = {num("d_min"),  num("d_max"), num("b1"), num("s1_min"),
                       num("s1_max"), num("b2"),    num("h1"), num("s2"),
                       num("ad_nm"),  num("pd_nm")};
    for (const auto& v : need)
      if (!v) {
        if (why)
          *why = std::string(kStem) + ".csv: row " + key +
                 " lacks a dimension the clamp is built from";
        return nullptr;
      }
    r.dMin = *num("d_min");
    r.dMax = *num("d_max");
    r.b1 = *num("b1");
    r.s1Min = *num("s1_min");
    r.s1Max = *num("s1_max");
    r.b2 = *num("b2");
    r.h1 = *num("h1");
    r.s2 = *num("s2");
    r.adNm = *num("ad_nm");
    r.pdNm = *num("pd_nm");
    out.push_back(std::move(r));
  }
  rows = std::move(out);
  return &*rows;
}

const HoseClampRow* FindHoseClamp(const std::string& sizeIn, std::string* why) {
  const std::vector<HoseClampRow>* rows = HoseClamps(why);
  if (rows == nullptr)
    return nullptr;
  std::string size = sizeIn;
  if (size.rfind("A ", 0) == 0)
    size = size.substr(2);
  for (const HoseClampRow& r : *rows)
    if (r.size == size)
      return &r;
  if (why) {
    // The nearest: the rows whose range starts closest to what was asked.
    double lo = 0.0;
    std::sscanf(size.c_str(), "%lf", &lo);
    std::vector<const HoseClampRow*> closest;
    for (const HoseClampRow& r : *rows)
      closest.push_back(&r);
    std::stable_sort(closest.begin(), closest.end(), [&](auto* a, auto* b) {
      return std::abs(a->dMin - lo) < std::abs(b->dMin - lo);
    });
    *why = "DIN 3017-1 carries no hose clamp \"" + sizeIn +
           "\" -- the nearest are " + closest[0]->size + " and " +
           closest[1]->size + "; it carries " + AllSizes(*rows);
  }
  return nullptr;
}

std::string KnownHoseClampBands() {
  std::string why;
  const std::vector<HoseClampRow>* rows = HoseClamps(&why);
  if (rows == nullptr)
    return why;
  std::set<double> bands;
  for (const HoseClampRow& r : *rows)
    bands.insert(r.b1);
  std::string out;
  for (double b : bands)
    out += (out.empty() ? "" : ", ") + Mm(b);
  return out;
}

const HoseClampRow* HoseClampFor(double odMm, std::optional<double> bandMm,
                                 std::string* why) {
  const std::vector<HoseClampRow>* rows = HoseClamps(why);
  if (rows == nullptr)
    return nullptr;
  if (!(odMm > 0.0) || !std::isfinite(odMm)) {
    if (why)
      *why = "a hose clamp is sized by the hose's outside diameter, not " +
             Mm(odMm);
    return nullptr;
  }
  if (bandMm) {
    bool known = false;
    for (const HoseClampRow& r : *rows)
      known = known || std::abs(r.b1 - *bandMm) < 1e-9;
    if (!known) {
      if (why)
        *why = "DIN 3017-1 has no " + Mm(*bandMm) +
               " mm band -- the bands are " + KnownHoseClampBands() + " mm";
      return nullptr;
    }
  }
  const HoseClampRow* best = nullptr;
  for (const HoseClampRow& r : *rows) {
    if (odMm < r.dMin - 1e-9 || odMm > r.dMax + 1e-9)
      continue;
    if (bandMm && std::abs(r.b1 - *bandMm) > 1e-9)
      continue;
    if (best == nullptr || r.b1 < best->b1 - 1e-9 ||
        (std::abs(r.b1 - best->b1) < 1e-9 && r.dMax < best->dMax))
      best = &r;
  }
  if (best == nullptr && why) {
    const HoseClampRow* lo = nullptr;
    const HoseClampRow* hi = nullptr;
    for (const HoseClampRow& r : *rows) {
      if (bandMm && std::abs(r.b1 - *bandMm) > 1e-9)
        continue;
      if (r.dMax < odMm && (lo == nullptr || r.dMax > lo->dMax))
        lo = &r;
      if (r.dMin > odMm && (hi == nullptr || r.dMin < hi->dMin))
        hi = &r;
    }
    *why = "no DIN 3017-1 hose clamp" +
           (bandMm ? " with a " + Mm(*bandMm) + " mm band" : std::string{}) +
           " holds a " + Mm(odMm) + " mm hose -- the nearest are " +
           (lo ? lo->size + " (to " + Mm(lo->dMax) + ")"
               : std::string("none below")) +
           " and " +
           (hi ? hi->size + " (from " + Mm(hi->dMin) + ")"
               : std::string("none above"));
  }
  return best;
}

std::string HoseClampDesignation(const HoseClampRow& r) {
  return "DIN 3017 A " + r.size;
}

} // namespace parts
